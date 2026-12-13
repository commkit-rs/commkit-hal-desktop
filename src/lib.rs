//! Desktop serial devices with commkit packet I/O. Protocol framing stays above the HAL.
mod native;
pub mod uart;
pub use serialport::{SerialPortInfo, SerialPortType, UsbPortInfo};
pub use uart::{DesktopSerial, SerialIo, SerialStream, UartDevice, UartLink, enumerate};
