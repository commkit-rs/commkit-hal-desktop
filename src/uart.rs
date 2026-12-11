use commkit::{ByteTransfer, DataLink};
use commkit_link_uart::{
    DataBits, Parity, StopBits, UartConfig, UartDataLink, UartError, UartPacket,
};
use std::io::{self, Read, Write};
use std::time::Duration;

/// Enumerate OS serial interfaces, including USB identification where available.
pub fn enumerate() -> io::Result<Vec<serialport::SerialPortInfo>> {
    let mut ports = serialport::available_ports().map_err(io::Error::other)?;
    ports.sort_by(|a, b| a.port_name.cmp(&b.port_name));
    Ok(ports)
}

/// Serial byte I/O plus driver queue status. Also permits deterministic simulated drivers.
pub trait SerialIo: Read + Write {
    fn bytes_to_read(&self) -> io::Result<u32>;
    fn bytes_to_write(&self) -> io::Result<u32>;
    fn clear(&self) -> io::Result<()>;
}

pub struct DesktopSerial {
    port: Box<dyn serialport::SerialPort>,
}
impl DesktopSerial {
    pub fn open(interface: &str, config: UartConfig) -> io::Result<Self> {
        let data_bits = match config.data_bits {
            DataBits::Seven => serialport::DataBits::Seven,
            DataBits::Eight => serialport::DataBits::Eight,
            DataBits::Nine => {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "desktop UART does not support nine data bits",
                ));
            }
        };
        let stop_bits = match config.stop_bits {
            StopBits::One => serialport::StopBits::One,
            StopBits::Two => serialport::StopBits::Two,
            StopBits::OnePointFive => {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "desktop UART does not support 1.5 stop bits",
                ));
            }
        };
        if config.baud_rate == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "baud rate must be nonzero",
            ));
        }
        let parity = match config.parity {
            Parity::None => serialport::Parity::None,
            Parity::Even => serialport::Parity::Even,
            Parity::Odd => serialport::Parity::Odd,
        };
        let port = serialport::new(interface, config.baud_rate)
            .data_bits(data_bits)
            .stop_bits(stop_bits)
            .parity(parity)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(10))
            .open()
            .map_err(io::Error::other)?;
        Ok(Self { port })
    }
}
impl Read for DesktopSerial {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.port.read(buf)
    }
}
impl Write for DesktopSerial {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.port.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.port.flush()
    }
}
impl SerialIo for DesktopSerial {
    fn bytes_to_read(&self) -> io::Result<u32> {
        self.port.bytes_to_read().map_err(io::Error::other)
    }
    fn bytes_to_write(&self) -> io::Result<u32> {
        self.port.bytes_to_write().map_err(io::Error::other)
    }
    fn clear(&self) -> io::Result<()> {
        self.port
            .clear(serialport::ClearBuffer::All)
            .map_err(io::Error::other)
    }
}

/// A native desktop UART, with N-byte packet chunks.
pub type UartDevice<const N: usize = 64> = UartLink<DesktopSerial, N>;

/// A queued packet link. Short writes are advanced exactly once; errors discard
/// the pending packet. Reopening/retrying a protocol transaction is caller policy.
pub struct UartLink<S, const N: usize = 64> {
    serial: S,
    tx: Option<UartPacket<N>>,
    written: usize,
    last_error: Option<io::Error>,
}
impl<const N: usize> UartDevice<N> {
    pub fn open(interface: &str, config: UartConfig) -> io::Result<Self> {
        if N == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "packet capacity must be nonzero",
            ));
        }
        Self::new(DesktopSerial::open(interface, config)?)
    }
}
impl<S: SerialIo, const N: usize> UartLink<S, N> {
    pub fn new(serial: S) -> io::Result<Self> {
        if N == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "packet capacity must be nonzero",
            ));
        }
        Ok(Self {
            serial,
            tx: None,
            written: 0,
            last_error: None,
        })
    }
    pub fn inner(&mut self) -> &mut S {
        &mut self.serial
    }
    pub fn release(self) -> S {
        self.serial
    }
    /// OS details for the most recent DataLink error, whose portable kind is UartError.
    pub fn take_io_error(&mut self) -> Option<io::Error> {
        self.last_error.take()
    }
    /// Discard queued input/output and local pending TX. Intended for opening a fresh session.
    pub fn clear(&mut self) -> io::Result<()> {
        self.tx = None;
        self.written = 0;
        self.serial.clear()
    }
    /// Probe the driver even while idle, so unplugging is observable without sending a request.
    pub fn check_connection(&self) -> io::Result<()> {
        self.serial.bytes_to_read().map(|_| ())
    }
    /// True only after all packet bytes were accepted and the driver reports TX drained.
    /// Driver/USB buffering determines the precision of physical completion.
    pub fn poll_tx(&mut self) -> io::Result<bool> {
        let result = self.advance_tx();
        if result.is_err() {
            self.tx = None;
        }
        result
    }
    fn advance_tx(&mut self) -> io::Result<bool> {
        let Some(packet) = self.tx.as_ref() else {
            return Ok(true);
        };
        if self.written < packet.len() {
            match self.serial.write(&packet.as_bytes()[self.written..]) {
                Ok(0) => {
                    return Err(io::Error::new(
                        io::ErrorKind::WriteZero,
                        "UART write made no progress",
                    ));
                }
                Ok(count) => self.written += count,
                Err(e) if transient(&e) => return Ok(false),
                Err(e) => return Err(e),
            }
            if self.written < packet.len() {
                return Ok(false);
            }
        }
        if self.serial.bytes_to_write()? != 0 {
            return Ok(false);
        }
        match self.serial.flush() {
            Ok(()) => {
                self.tx = None;
                Ok(true)
            }
            Err(e) if transient(&e) => Ok(false),
            Err(e) => Err(e),
        }
    }
}
impl<S: SerialIo, const N: usize> UartLink<S, N> {
    pub fn send_packet(&mut self, packet: &UartPacket<N>) -> io::Result<()> {
        if self.tx.is_some() {
            return Err(io::Error::new(io::ErrorKind::WouldBlock, "UART TX busy"));
        }
        self.tx = Some(*packet);
        self.written = 0;
        Ok(())
    }
    pub fn receive_packet(&mut self) -> io::Result<Option<UartPacket<N>>> {
        let available = self.serial.bytes_to_read()? as usize;
        if available == 0 {
            return Ok(None);
        }
        let mut bytes = [0; N];
        match self.serial.read(&mut bytes[..available.min(N)]) {
            Ok(0) => Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "UART disconnected during read",
            )),
            Ok(count) => Ok(Some(
                UartPacket::new(&bytes[..count]).expect("bounded read"),
            )),
            Err(e) if transient(&e) => Ok(None),
            Err(e) => Err(e),
        }
    }
}
impl<S: SerialIo, const N: usize> DataLink for UartLink<S, N> {
    type Packet = UartPacket<N>;
    type PhysicalConfig = UartConfig;
    type Error = UartError;
    fn send(&mut self, packet: &Self::Packet) -> Result<(), UartError> {
        self.send_packet(packet).map_err(|e| {
            let kind = if e.kind() == io::ErrorKind::WouldBlock {
                UartError::TxBusy
            } else {
                UartError::Other
            };
            self.last_error = Some(e);
            kind
        })
    }
    fn recv(&mut self) -> Result<Option<Self::Packet>, UartError> {
        self.receive_packet().map_err(|e| {
            self.last_error = Some(e);
            UartError::Other
        })
    }
}
impl<S: SerialIo, const N: usize> UartDataLink for UartLink<S, N> {}
fn transient(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[derive(Default)]
    struct Mock {
        tx: Vec<u8>,
        rx: io::Cursor<Vec<u8>>,
        queued: u32,
        fail: bool,
    }
    impl Read for Mock {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.rx.read(buf)
        }
    }
    impl Write for Mock {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if self.fail {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            let count = buf.len().min(2);
            self.tx.extend_from_slice(&buf[..count]);
            Ok(count)
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    impl SerialIo for Mock {
        fn bytes_to_read(&self) -> io::Result<u32> {
            if self.fail {
                return Err(io::ErrorKind::NotConnected.into());
            }
            Ok((self.rx.get_ref().len() as u64 - self.rx.position()) as u32)
        }
        fn bytes_to_write(&self) -> io::Result<u32> {
            Ok(self.queued)
        }
        fn clear(&self) -> io::Result<()> {
            Ok(())
        }
    }
    #[test]
    fn short_writes_busy_and_driver_completion() {
        let mut link = UartLink::<_, 8>::new(Mock {
            queued: 1,
            ..Default::default()
        })
        .unwrap();
        let packet = UartPacket::new(&[1, 2, 3, 4, 5]).unwrap();
        link.send(&packet).unwrap();
        assert_eq!(link.send(&packet).unwrap_err(), UartError::TxBusy);
        for _ in 0..4 {
            assert!(!link.poll_tx().unwrap());
        }
        assert_eq!(link.inner().tx, [1, 2, 3, 4, 5]);
        link.inner().queued = 0;
        assert!(link.poll_tx().unwrap());
    }
    #[test]
    fn disconnect_drops_pending_suffix_and_is_detected_while_idle() {
        let mut link = UartLink::<_, 8>::new(Mock::default()).unwrap();
        link.send(&UartPacket::new(&[1, 2, 3, 4]).unwrap()).unwrap();
        assert!(!link.poll_tx().unwrap());
        link.inner().fail = true;
        assert!(link.poll_tx().is_err());
        assert!(link.check_connection().is_err());
        link.inner().fail = false;
        assert!(link.poll_tx().unwrap());
        assert_eq!(link.inner().tx, [1, 2]);
    }
    #[test]
    fn receive_chunks_and_reject_zero_capacity() {
        assert!(UartLink::<_, 0>::new(Mock::default()).is_err());
        let mut link = UartLink::<_, 2>::new(Mock {
            rx: io::Cursor::new(vec![1, 2, 3]),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(link.recv().unwrap().unwrap().as_bytes(), [1, 2]);
        assert_eq!(link.recv().unwrap().unwrap().as_bytes(), [3]);
        assert!(link.recv().unwrap().is_none());
    }
    #[test]
    fn unsupported_settings_fail_before_opening() {
        let mut config = UartConfig::new_8n1(115200);
        config.data_bits = DataBits::Nine;
        assert_eq!(
            DesktopSerial::open("missing", config).err().unwrap().kind(),
            io::ErrorKind::Unsupported
        );
        config.data_bits = DataBits::Eight;
        config.stop_bits = StopBits::OnePointFive;
        assert_eq!(
            DesktopSerial::open("missing", config).err().unwrap().kind(),
            io::ErrorKind::Unsupported
        );
    }
}
