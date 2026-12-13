//! Nonblocking SocketCAN links. Linux owns interface configuration and bit timing.
mod link;
mod wire;

pub use link::CanLink;

use ::socketcan::{
    CanCtrlMode, CanInterface,
    nl::{InterfaceDetails, Mtu},
};
use commkit_link_can::{CanBusConfig, CanError};
use nix::{ifaddrs::getifaddrs, libc, net::if_::InterfaceFlags};
use std::io;

#[derive(Debug, Clone)]
pub struct CanDevice {
    pub name: String,
    pub is_up: bool,
    pub fd_capable: bool,
    pub baud_rate: Option<u32>,
    pub fd_baud_rate: Option<u32>,
    index: u32,
}

/// Includes physical and virtual CAN devices regardless of the interface name.
pub fn enumerate() -> io::Result<Vec<CanDevice>> {
    let mut devices = Vec::new();
    for addr in getifaddrs()? {
        let Some(link) = addr.address.as_ref().and_then(|a| a.as_link_addr()) else {
            continue;
        };
        if link.hatype() != libc::ARPHRD_CAN {
            continue;
        }
        let index = link.ifindex() as u32;
        let details = CanInterface::open_iface(index)
            .details()
            .unwrap_or_default();
        let can = details.can;
        devices.push(CanDevice {
            name: addr.interface_name,
            is_up: addr.flags.contains(InterfaceFlags::IFF_UP),
            fd_capable: details.mtu == Some(Mtu::Fd)
                || can.data_bit_timing_const.is_some()
                || can
                    .ctrl_mode_supported
                    .is_some_and(|m| m & CanCtrlMode::Fd.mask() != 0),
            baud_rate: can.bit_timing.map(|t| t.bitrate),
            fd_baud_rate: can.data_bit_timing.map(|t| t.bitrate),
            index,
        });
    }
    devices.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(devices)
}

fn verify(details: &InterfaceDetails, config: &CanBusConfig) -> Result<(), CanError> {
    if details.can.state == Some(::socketcan::nl::CanState::BusOff) {
        return Err(CanError::BusOff);
    }
    if !details.is_up {
        return Err(CanError::NotOpen);
    }
    if !config.fd_enabled && config.fd_baud_rate.is_some() {
        return Err(CanError::InvalidFormat);
    }
    if config.fd_enabled && details.mtu != Some(Mtu::Fd) {
        return Err(CanError::FdNotSupported);
    }
    let can = &details.can;
    if config.baud_rate == 0
        || config.fd_baud_rate == Some(0)
        || can
            .bit_timing
            .is_some_and(|t| t.bitrate != config.baud_rate)
        || config
            .fd_baud_rate
            .zip(can.data_bit_timing)
            .is_some_and(|(rate, t)| t.bitrate != rate)
    {
        return Err(CanError::UnsupportedBitTiming);
    }
    let silent = can
        .ctrl_mode
        .is_some_and(|m| m.has_mode(CanCtrlMode::ListenOnly));
    if silent != config.listen_only {
        return Err(CanError::Unsupported);
    }
    Ok(())
}
