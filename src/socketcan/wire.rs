use ::socketcan::{CanSocket, Socket, SocketOptions};
use commkit_link_can::{CanError, CanFrame, CanId};
use nix::libc::{self, CAN_EFF_FLAG, CAN_MTU, CAN_RTR_FLAG, CANFD_MTU};
use std::{io, os::fd::AsRawFd};

pub(super) fn open(index: u32, fd: bool) -> Result<CanSocket, CanError> {
    let socket = CanSocket::open_iface(index).map_err(|_| CanError::NotOpen)?;
    socket.set_nonblocking(true).map_err(map_error)?;
    socket.set_recv_own_msgs(true).map_err(map_error)?;
    if fd {
        socket
            .set_socket_option_int(libc::SOL_CAN_RAW, libc::CAN_RAW_FD_FRAMES, 1)
            .map_err(|_| CanError::FdNotSupported)?;
    }
    Ok(socket)
}

fn map_error(error: io::Error) -> CanError {
    match error.raw_os_error() {
        Some(libc::ENETDOWN | libc::ENODEV | libc::ENXIO) => CanError::NotOpen,
        Some(libc::ENOBUFS | libc::EAGAIN) => CanError::TxBusy,
        Some(libc::EOPNOTSUPP) => CanError::Unsupported,
        Some(libc::EINVAL) => CanError::InvalidFormat,
        _ => CanError::TransmitFailed,
    }
}

// Linux can_frame and canfd_frame share the same eight-byte header and payload offset.
fn encode(frame: &CanFrame, raw: &mut [u8; CANFD_MTU]) -> Result<usize, CanError> {
    frame.validate()?;
    let mut id = match frame.id {
        CanId::Standard(id) => u32::from(id),
        CanId::Extended(id) => id | CAN_EFF_FLAG,
    };
    if frame.rtr {
        id |= CAN_RTR_FLAG;
    }
    raw[..4].copy_from_slice(&id.to_ne_bytes());
    raw[4] = frame.data().len() as u8;
    if frame.fd {
        raw[5] = libc::CANFD_FDF as u8;
        if frame.brs {
            raw[5] |= libc::CANFD_BRS as u8;
        }
    }
    if !frame.rtr {
        raw[8..8 + frame.data().len()].copy_from_slice(frame.data());
    }
    Ok(if frame.fd { CANFD_MTU } else { CAN_MTU })
}

fn decode(raw: &[u8]) -> Result<CanFrame, CanError> {
    let fd = match raw.len() {
        CAN_MTU => false,
        CANFD_MTU => true,
        _ => return Err(CanError::InvalidFormat),
    };
    let id = u32::from_ne_bytes(raw[..4].try_into().unwrap());
    if id & libc::CAN_ERR_FLAG != 0 {
        return Err(CanError::InvalidFormat);
    }
    let rtr = id & CAN_RTR_FLAG != 0;
    let id = if id & CAN_EFF_FLAG != 0 {
        CanId::Extended(id & libc::CAN_EFF_MASK)
    } else {
        CanId::Standard((id & libc::CAN_SFF_MASK) as u16)
    };
    let data = raw[8..]
        .get(..usize::from(raw[4]))
        .ok_or(CanError::DataTooLong)?;
    let brs = fd && raw[5] & libc::CANFD_BRS as u8 != 0;
    CanFrame::new(id, fd, brs, rtr, data)
}

pub(super) fn send(socket: &CanSocket, frame: &CanFrame) -> Result<(), CanError> {
    let mut raw = [0; CANFD_MTU];
    let size = encode(frame, &mut raw)?;
    match socket
        .as_raw_socket()
        .send(&raw[..size])
        .map_err(map_error)?
    {
        n if n == size => Ok(()),
        _ => Err(CanError::TransmitFailed),
    }
}

pub(super) enum Event {
    Confirmed,
    Frame(CanFrame),
}

pub(super) fn receive(socket: &impl AsRawFd) -> Result<Option<Event>, CanError> {
    let mut raw = [0u8; CANFD_MTU];
    let mut iov = libc::iovec {
        iov_base: raw.as_mut_ptr().cast(),
        iov_len: raw.len(),
    };
    // SAFETY: unused msghdr fields are zero, and the single writable buffer lives through recvmsg.
    let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
    msg.msg_iov = &mut iov;
    msg.msg_iovlen = 1;
    let size = unsafe { libc::recvmsg(socket.as_raw_fd(), &mut msg, libc::MSG_DONTWAIT) };
    if size < 0 {
        let error = io::Error::last_os_error();
        return match error.kind() {
            io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted => Ok(None),
            _ => Err(map_error(error)),
        };
    }
    if msg.msg_flags & libc::MSG_TRUNC != 0 {
        return Err(CanError::Overrun);
    }
    if msg.msg_flags & libc::MSG_CONFIRM != 0 {
        return Ok(Some(Event::Confirmed));
    }
    decode(&raw[..size as usize]).map(|frame| Some(Event::Frame(frame)))
}
