//! Desktop hardware discovery is separate from the lifetime of an open link.
use crate::{Interface, InterfaceKind};
use std::{
    collections::{HashMap, HashSet},
    io,
    sync::{Arc, Mutex, Weak},
};

#[derive(Debug, Clone)]
pub struct DeviceDescriptor {
    /// Provider-qualified, persisted hardware identity.
    pub id: String,
    pub name: String,
    pub interfaces: Vec<InterfaceDescriptor>,
}

#[derive(Debug, Clone)]
pub struct InterfaceDescriptor {
    /// Local to the device. The empty key means the default interface.
    pub key: String,
    pub name: String,
    pub kind: InterfaceKind,
    pub listen_only: bool,
    /// Requires explicit selection, e.g. an optional vendor extension.
    pub optional: bool,
}

impl InterfaceDescriptor {
    pub fn new(key: impl Into<String>, name: impl Into<String>, kind: InterfaceKind) -> Self {
        Self {
            key: key.into(),
            name: name.into(),
            kind,
            listen_only: matches!(kind, InterfaceKind::Can { .. }),
            optional: false,
        }
    }
}
impl From<&Interface> for DeviceDescriptor {
    fn from(interface: &Interface) -> Self {
        Self {
            id: interface.id(),
            name: interface.to_string(),
            interfaces: vec![InterfaceDescriptor::new(
                "",
                interface.name(),
                interface.kind(),
            )],
        }
    }
}

struct OpenDevice<T> {
    resource: T,
    claimed: Mutex<HashSet<String>>,
}

/// A session belongs to one application. Providers decide what is shared
/// (a USB connection, a driver handle, or just discovery metadata).
pub struct DeviceManager<T> {
    devices: HashMap<String, Weak<OpenDevice<T>>>,
}
impl<T> Default for DeviceManager<T> {
    fn default() -> Self {
        Self {
            devices: HashMap::new(),
        }
    }
}
impl<T> DeviceManager<T> {
    /// Open the hardware on first use and reserve one independent interface.
    pub fn acquire(
        &mut self,
        id: &str,
        key: &str,
        open: impl FnOnce() -> io::Result<T>,
    ) -> io::Result<InterfaceLease<T>> {
        self.devices.retain(|_, v| v.strong_count() > 0);
        let device = match self.devices.get(id).and_then(Weak::upgrade) {
            Some(device) => device,
            None => {
                let device = Arc::new(OpenDevice {
                    resource: open()?,
                    claimed: Mutex::default(),
                });
                self.devices.insert(id.into(), Arc::downgrade(&device));
                device
            }
        };
        if !device.claimed.lock().unwrap().insert(key.into()) {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                "Interface is already open",
            ));
        }
        Ok(InterfaceLease {
            device,
            key: key.into(),
        })
    }
}

/// Dropping the last lease also drops the shared device resource.
pub struct InterfaceLease<T> {
    device: Arc<OpenDevice<T>>,
    key: String,
}
impl<T> InterfaceLease<T> {
    pub fn device(&self) -> &T {
        &self.device.resource
    }
    pub fn key(&self) -> &str {
        &self.key
    }
}
impl<T> Drop for InterfaceLease<T> {
    fn drop(&mut self) {
        self.device.claimed.lock().unwrap().remove(&self.key);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn one_open_per_board_and_exclusive_channels() {
        let mut devices = DeviceManager::default();
        let owner = Arc::new(());
        let first = devices
            .acquire("board", "can0", || Ok(owner.clone()))
            .unwrap();
        let other = devices.acquire("board", "uart", || panic!()).unwrap();
        assert!(std::ptr::eq(first.device(), other.device()));
        assert!(devices.acquire("board", "can0", || panic!()).is_err());
        drop(first);
        drop(devices.acquire("board", "can0", || panic!()).unwrap());
        assert_eq!(Arc::strong_count(&owner), 2);
        drop(other);
        assert_eq!(Arc::strong_count(&owner), 1);
        assert!(
            devices
                .acquire("board", "can0", || Err(io::Error::other("unplugged")))
                .is_err()
        );
        assert!(devices.acquire("board", "can0", || Ok(owner)).is_ok());
    }
}
