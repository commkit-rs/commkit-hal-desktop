//! Desktop interface discovery, UART and CAN I/O.
mod device;
mod discovery;
mod native;
#[cfg(all(target_os = "linux", feature = "socketcan"))]
pub mod socketcan;
pub mod uart;

pub use device::{DeviceDescriptor, DeviceManager, InterfaceDescriptor, InterfaceLease};
pub use discovery::{Discovery, DiscoveryError, Interface, InterfaceKind, enumerate_interfaces};
pub use serialport::{SerialPortInfo, SerialPortType, UsbPortInfo};
pub use uart::{DesktopSerial, SerialIo, SerialStream, UartDevice, UartLink, enumerate};
