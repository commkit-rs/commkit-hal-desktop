use crate::{SerialPortInfo, SerialPortType, uart};
use std::{error::Error, fmt};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum InterfaceKind {
    Uart,
    Can { fd_capable: bool },
}

#[derive(Debug)]
#[non_exhaustive]
pub enum Interface {
    Uart(SerialPortInfo),
    #[cfg(all(target_os = "linux", feature = "socketcan"))]
    SocketCan(crate::socketcan::CanDevice),
}

impl Interface {
    /// Provider-qualified address for matching entries across refreshes.
    /// The OS can reassign addresses when devices reconnect.
    pub fn id(&self) -> String {
        match self {
            Self::Uart(port) => format!("uart:{}", port.port_name),
            #[cfg(all(target_os = "linux", feature = "socketcan"))]
            Self::SocketCan(device) => format!("socketcan:{}", device.name),
        }
    }

    pub fn name(&self) -> &str {
        match self {
            Self::Uart(port) => &port.port_name,
            #[cfg(all(target_os = "linux", feature = "socketcan"))]
            Self::SocketCan(device) => &device.name,
        }
    }

    pub fn kind(&self) -> InterfaceKind {
        match self {
            Self::Uart(_) => InterfaceKind::Uart,
            #[cfg(all(target_os = "linux", feature = "socketcan"))]
            Self::SocketCan(device) => InterfaceKind::Can {
                fd_capable: device.fd_capable,
            },
        }
    }
}

impl fmt::Display for Interface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Uart(port) => {
                write!(f, "UART  {}  ", port.port_name)?;
                match &port.port_type {
                    SerialPortType::UsbPort(usb) => write!(
                        f,
                        "USB {:04X}:{:04X}  serial={}  {}",
                        usb.vid,
                        usb.pid,
                        usb.serial_number.as_deref().unwrap_or("?"),
                        usb.product.as_deref().unwrap_or("")
                    ),
                    kind => write!(f, "{kind:?}"),
                }
            }
            #[cfg(all(target_os = "linux", feature = "socketcan"))]
            Self::SocketCan(device) => write!(
                f,
                "CAN   {}  SocketCAN  {}  {}",
                device.name,
                if device.fd_capable {
                    "Classic/FD"
                } else {
                    "Classic"
                },
                if device.is_up { "up" } else { "down" }
            ),
        }
    }
}

#[derive(Debug)]
pub struct DiscoveryError {
    pub provider: &'static str,
    pub source: Box<dyn Error + Send + Sync>,
}

#[derive(Debug, Default)]
pub struct Discovery {
    pub interfaces: Vec<Interface>,
    pub errors: Vec<DiscoveryError>,
}

impl Discovery {
    fn collect<T, E: Error + Send + Sync + 'static>(
        &mut self,
        provider: &'static str,
        result: Result<Vec<T>, E>,
        wrap: fn(T) -> Interface,
    ) {
        match result {
            Ok(devices) => self.interfaces.extend(devices.into_iter().map(wrap)),
            Err(error) => self.errors.push(DiscoveryError {
                provider,
                source: Box::new(error),
            }),
        }
    }
}

/// Query each enabled provider independently without opening any interface.
pub fn enumerate_interfaces() -> Discovery {
    let mut result = Discovery::default();
    result.collect("UART", uart::enumerate(), Interface::Uart);
    #[cfg(all(target_os = "linux", feature = "socketcan"))]
    result.collect(
        "SocketCAN",
        crate::socketcan::enumerate(),
        Interface::SocketCan,
    );
    result
}
