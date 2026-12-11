//! Desktop serial devices with commkit packet I/O. Protocol framing stays above the HAL.
pub mod uart;
pub use serialport::{SerialPortInfo, SerialPortType, UsbPortInfo};
pub use uart::{DesktopSerial, SerialIo, UartDevice, UartLink, enumerate};
