use crate::native::{CAPACITY, NativePort};
use commkit::{DataLink, ReadStream, WriteStream};
use commkit_link_uart::{
    DataBits, Parity, StopBits, StreamPacketLink, TrackedUart, UartConfig, UartDataLink, UartError,
    UartPacket,
};
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::time::Duration;

/// Enumerate OS serial interfaces, including USB identification where available.
pub fn enumerate() -> io::Result<Vec<serialport::SerialPortInfo>> {
    #[cfg(target_os = "linux")]
    let mut ports = linux_ports()?;
    #[cfg(not(target_os = "linux"))]
    let mut ports = serialport::available_ports().map_err(io::Error::other)?;
    ports.sort_by(|a, b| a.port_name.cmp(&b.port_name));
    Ok(ports)
}

#[cfg(target_os = "linux")]
fn linux_ports() -> io::Result<Vec<serialport::SerialPortInfo>> {
    use std::{fs, os::unix::fs::FileTypeExt};

    // serialport's sysfs backend assumes this directory can be read, and
    // skips USB ports whose device metadata isn't visible in a container.
    let mut ports = if fs::read_dir("/sys/class/tty").is_ok() {
        serialport::available_ports().map_err(io::Error::other)?
    } else {
        Vec::new()
    };
    for entry in fs::read_dir("/dev")? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        let serial = ["ttyUSB", "ttyACM", "ttyAMA", "ttyTHS", "ttyS", "rfcomm"]
            .iter()
            .any(|prefix| {
                name.strip_prefix(prefix)
                    .is_some_and(|n| !n.is_empty() && n.bytes().all(|c| c.is_ascii_digit()))
            });
        // Read the node itself: bind mounts can cover a regular directory entry.
        if !serial
            || !entry
                .path()
                .metadata()
                .is_ok_and(|m| m.file_type().is_char_device())
        {
            continue;
        }
        // The 8250 driver also creates ttyS nodes for unused slots (PORT_UNKNOWN).
        if name.starts_with("ttyS")
            && fs::read_to_string(format!("/sys/class/tty/{name}/type"))
                .is_ok_and(|kind| kind.trim() == "0")
        {
            continue;
        }
        let port_name = format!("/dev/{name}");
        if !ports.iter().any(|p| p.port_name == port_name) {
            ports.push(serialport::SerialPortInfo {
                port_name,
                port_type: serialport::SerialPortType::Unknown,
            });
        }
    }
    Ok(ports)
}

/// Driver integration. Use DesktopSerial::from_port for drivers that may block.
pub trait SerialIo: Read + Write {
    fn bytes_to_read(&self) -> io::Result<u32>;
    fn bytes_to_write(&self) -> io::Result<u32>;
    fn clear(&self) -> io::Result<()>;
    fn set_baud(&mut self, _baud: u32) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

impl SerialIo for Box<dyn serialport::SerialPort> {
    fn bytes_to_read(&self) -> io::Result<u32> {
        self.as_ref().bytes_to_read().map_err(io::Error::other)
    }
    fn bytes_to_write(&self) -> io::Result<u32> {
        self.as_ref().bytes_to_write().map_err(io::Error::other)
    }
    fn set_baud(&mut self, baud: u32) -> io::Result<()> {
        self.as_mut().set_baud_rate(baud).map_err(io::Error::other)
    }
    fn clear(&self) -> io::Result<()> {
        self.as_ref()
            .clear(serialport::ClearBuffer::All)
            .map_err(io::Error::other)
    }
}

pub type DesktopSerial = SerialStream<NativePort>;
pub type UartDevice<const N: usize = 64> = UartLink<NativePort, N>;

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
            // Windows applies this timeout to the entire write, including wire time.
            .timeout(Duration::from_millis(
                100 + (CAPACITY as u64 * 12_000).div_ceil(config.baud_rate as u64),
            ))
            .open()
            .map_err(io::Error::other)?;
        Self::from_port(port)
    }

    /// Isolate a potentially blocking driver on a dedicated thread.
    pub fn from_port(port: impl SerialIo + Send + 'static) -> io::Result<Self> {
        Ok(Self::new(NativePort::new(port)?))
    }
}

pub struct SerialStream<S> {
    serial: S,
    rx: VecDeque<u8>,
    last_error: Option<io::Error>,
}

impl<S: SerialIo> SerialStream<S> {
    /// Wrap a driver whose reads, writes and queue checks already return immediately.
    pub fn new(serial: S) -> Self {
        Self {
            serial,
            rx: VecDeque::new(),
            last_error: None,
        }
    }

    pub fn into_link<const N: usize>(self) -> io::Result<UartLink<S, N>> {
        check_capacity(N)?;
        Ok(UartLink(StreamPacketLink::new(self)))
    }

    pub fn take_io_error(&mut self) -> Option<io::Error> {
        self.last_error.take()
    }

    pub fn clear(&mut self) -> io::Result<()> {
        self.rx.clear();
        self.last_error = None;
        self.serial.clear()
    }

    fn result<T>(&mut self, result: io::Result<T>, pending: T) -> Result<T, UartError> {
        match result {
            Ok(value) => Ok(value),
            Err(error) if transient(&error) => Ok(pending),
            Err(error) => {
                self.last_error = Some(error);
                Err(UartError::Other)
            }
        }
    }

    fn read_port(&mut self, out: &mut [u8]) -> io::Result<usize> {
        let n = out.len().min(self.serial.bytes_to_read()? as usize);
        if n == 0 {
            return Ok(0);
        }
        match self.serial.read(&mut out[..n])? {
            0 => Err(io::ErrorKind::UnexpectedEof.into()),
            count => Ok(count),
        }
    }
}

impl<S: SerialIo> ReadStream for SerialStream<S> {
    type Error = UartError;
    fn poll_rx(&mut self) -> Result<(), UartError> {
        let free = CAPACITY - self.rx.len();
        if free == 0 {
            return Ok(());
        }
        let mut bytes = [0; CAPACITY];
        let result = self.read_port(&mut bytes[..free]);
        let n = self.result(result, 0)?;
        self.rx.extend(&bytes[..n]);
        Ok(())
    }
    fn available(&self) -> usize {
        self.rx.len() + self.serial.bytes_to_read().unwrap_or(0) as usize
    }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, UartError> {
        if out.is_empty() {
            return Ok(0);
        }
        if !self.rx.is_empty() {
            let n = out.len().min(self.rx.len());
            self.rx.read_exact(&mut out[..n]).expect("buffered prefix");
            return Ok(n);
        }
        let result = self.read_port(out);
        self.result(result, 0)
    }
    fn peek(&self) -> &[u8] {
        self.rx.as_slices().0
    }
    fn consume(&mut self, count: usize) -> usize {
        let n = count.min(self.rx.len());
        self.rx.drain(..n);
        n
    }
}

impl<S: SerialIo> WriteStream for SerialStream<S> {
    type Error = UartError;
    fn writable(&self) -> usize {
        if self.drained() { CAPACITY } else { 0 }
    }
    fn drained(&self) -> bool {
        matches!(self.serial.bytes_to_write(), Ok(0))
    }
    fn write(&mut self, bytes: &[u8]) -> Result<usize, UartError> {
        if bytes.is_empty() {
            return Ok(0);
        }
        let result = self.serial.write(bytes);
        self.result(result, 0)
    }
    fn poll_drain(&mut self) -> Result<bool, UartError> {
        let result = self.serial.bytes_to_write().and_then(|count| {
            if count != 0 {
                return Ok(false);
            }
            self.serial.flush().map(|_| true)
        });
        self.result(result, false)
    }
}

pub struct UartLink<S, const N: usize = 64>(StreamPacketLink<SerialStream<S>, N>);

impl<const N: usize> UartDevice<N> {
    pub fn open(interface: &str, config: UartConfig) -> io::Result<Self> {
        check_capacity(N)?;
        DesktopSerial::open(interface, config)?.into_link()
    }
}

fn check_capacity(n: usize) -> io::Result<()> {
    if n == 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "packet capacity must be nonzero",
        ));
    }
    Ok(())
}

impl<S: SerialIo, const N: usize> UartLink<S, N> {
    pub fn new(serial: S) -> io::Result<Self> {
        SerialStream::new(serial).into_link()
    }
    pub fn inner(&mut self) -> &mut S {
        &mut self.0.inner().serial
    }
    pub fn release(self) -> S {
        self.0.release().serial
    }
    pub fn take_io_error(&mut self) -> Option<io::Error> {
        self.0.inner().take_io_error()
    }
    pub fn clear(&mut self) -> io::Result<()> {
        self.0.cancel_tx();
        self.0.inner().clear()
    }
    pub fn set_baud(&mut self, baud: u32) -> io::Result<()> {
        if baud == 0 {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        if !self.0.drained() {
            return Err(io::ErrorKind::WouldBlock.into());
        }
        self.inner().set_baud(baud)
    }
    pub fn check_connection(&self) -> io::Result<()> {
        match self.0.stream().serial.bytes_to_read() {
            Err(e) if !transient(&e) => Err(e),
            _ => Ok(()),
        }
    }
    pub fn poll_tx(&mut self) -> io::Result<bool> {
        self.0.poll_tx().map_err(|e| self.io_error(e.error))
    }
    pub fn send_packet(&mut self, packet: &UartPacket<N>) -> io::Result<()> {
        self.0.send(packet).map_err(|e| self.io_error(e))
    }
    pub fn receive_packet(&mut self) -> io::Result<Option<UartPacket<N>>> {
        self.0.recv().map_err(|e| self.io_error(e))
    }
    fn io_error(&mut self, error: UartError) -> io::Error {
        if error == UartError::TxBusy {
            return io::ErrorKind::WouldBlock.into();
        }
        self.take_io_error()
            .unwrap_or_else(|| io::Error::other(format!("{error:?}")))
    }
}

impl<S: SerialIo, const N: usize> DataLink for UartLink<S, N> {
    type Packet = UartPacket<N>;
    type PhysicalConfig = UartConfig;
    type Error = UartError;
    fn send(&mut self, packet: &Self::Packet) -> Result<(), UartError> {
        self.0.send(packet)
    }
    fn recv(&mut self) -> Result<Option<Self::Packet>, UartError> {
        self.0.recv()
    }
}
impl<S: SerialIo, const N: usize> UartDataLink for UartLink<S, N> {}
impl<S: SerialIo, const N: usize> TrackedUart for UartLink<S, N> {
    fn poll_tx(&mut self) -> Result<bool, UartError> {
        TrackedUart::poll_tx(&mut self.0)
    }
    fn cancel_tx(&mut self) {
        self.0.cancel_tx();
    }
    fn drained(&mut self) -> bool {
        self.0.drained()
    }
    fn poll_drain(&mut self) -> Result<bool, UartError> {
        self.0.poll_drain()
    }
}

pub(crate) fn transient(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}
