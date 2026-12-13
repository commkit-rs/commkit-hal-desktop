use super::{
    CanDevice, verify,
    wire::{self, Event},
};
use ::socketcan::{
    CanInterface, CanSocket,
    nl::{CanState, InterfaceDetails},
};
use commkit::{ConfigurableLink, DataLink};
use commkit_link_can::{
    CanBusConfig, CanBusState, CanDataLink, CanError, CanErrorCounters, CanFilter,
    CanFilterBackend, CanFilterError, CanFrame, CanRxQueueId, CanRxQueues, TrackedCan,
};
use std::{collections::VecDeque, io};

const RX_CAPACITY: usize = 4096;

#[derive(PartialEq)]
enum Tx {
    Idle,
    Untracked,
    Pending,
    Confirmed,
}

struct Channel {
    socket: CanSocket,
    config: CanBusConfig,
}

/// One nonblocking Linux CAN socket. Open validates the existing Linux settings.
/// TX completion uses the kernel's own-message confirmation. Aborting stops
/// tracking but cannot recall a frame already queued by the driver.
pub struct CanLink {
    index: u32,
    channel: Option<Channel>,
    tx: Tx,
    received: VecDeque<CanFrame>,
    filters: Option<Vec<CanFilter>>,
    staged: Vec<CanFilter>,
}

impl CanLink {
    pub fn new(device: &CanDevice) -> Self {
        Self {
            index: device.index,
            channel: None,
            tx: Tx::Idle,
            received: VecDeque::new(),
            filters: None,
            staged: Vec::new(),
        }
    }

    /// Select a named interface, e.g. `can0` or `vcan0`, without opening it.
    pub fn from_name(name: &str) -> io::Result<Self> {
        let device = super::enumerate()?
            .into_iter()
            .find(|d| d.name == name)
            .ok_or_else(|| {
                io::Error::new(io::ErrorKind::NotFound, "SocketCAN interface not found")
            })?;
        Ok(Self::new(&device))
    }

    fn details(&self) -> Result<InterfaceDetails, CanError> {
        CanInterface::open_iface(self.index)
            .details()
            .map_err(|_| CanError::NotOpen)
    }

    fn channel(&self) -> Result<&Channel, CanError> {
        self.channel.as_ref().ok_or(CanError::NotOpen)
    }

    fn require_idle(&mut self) -> Result<(), CanError> {
        if self.tx == Tx::Untracked {
            self.poll_tx()?;
        }
        if self.tx != Tx::Idle {
            return Err(CanError::TxBusy);
        }
        Ok(())
    }

    // Keep kernel echoes visible even when a task subscribes only to the response ID.
    fn pump(&mut self, waiting_for_tx: bool) -> Result<(), CanError> {
        for _ in 0..32 {
            match wire::receive(&self.channel()?.socket)? {
                None => break,
                Some(Event::Confirmed) => {
                    self.tx = match self.tx {
                        Tx::Pending | Tx::Confirmed => Tx::Confirmed,
                        _ => Tx::Idle,
                    };
                    if waiting_for_tx {
                        break;
                    }
                }
                Some(Event::Frame(frame)) => {
                    if let Some(filters) = &self.filters
                        && !matches(filters, &frame)
                    {
                        continue;
                    }
                    if self.received.len() == RX_CAPACITY {
                        return Err(CanError::Overrun);
                    }
                    self.received.push_back(frame);
                    if !waiting_for_tx {
                        break;
                    }
                }
            }
        }
        Ok(())
    }
}

impl DataLink for CanLink {
    type Packet = CanFrame;
    type PhysicalConfig = CanBusConfig;
    type Error = CanError;

    fn send(&mut self, frame: &CanFrame) -> Result<(), CanError> {
        self.require_idle()?;
        let channel = self.channel()?;
        if channel.config.listen_only {
            return Err(CanError::Unsupported);
        }
        if frame.fd && !channel.config.fd_enabled {
            return Err(CanError::FdNotSupported);
        }
        wire::send(&channel.socket, frame)?;
        self.tx = Tx::Untracked;
        Ok(())
    }

    fn recv(&mut self) -> Result<Option<CanFrame>, CanError> {
        self.channel()?;
        if self.received.is_empty() {
            self.pump(false)?;
        }
        Ok(self.received.pop_front())
    }
}

impl TrackedCan for CanLink {
    fn send_tracked(&mut self, frame: &CanFrame) -> Result<(), CanError> {
        self.send(frame)?;
        self.tx = Tx::Pending;
        Ok(())
    }

    fn poll_tx(&mut self) -> Result<bool, CanError> {
        self.channel()?;
        if matches!(self.tx, Tx::Pending | Tx::Untracked)
            && let Err(error) = self.pump(true)
        {
            self.abort_tracked();
            return Err(error);
        }
        if self.tx == Tx::Confirmed {
            self.tx = Tx::Idle;
        }
        Ok(self.tx == Tx::Idle)
    }

    fn abort_tracked(&mut self) {
        // A queued frame cannot be recalled. Replace its socket to isolate late confirmations.
        if matches!(self.tx, Tx::Pending | Tx::Untracked)
            && let Some(channel) = &mut self.channel
        {
            match wire::open(self.index, channel.config.fd_enabled) {
                Ok(socket) => channel.socket = socket,
                Err(_) => self.channel = None,
            }
        }
        self.tx = Tx::Idle;
    }
}

impl CanDataLink for CanLink {
    fn open(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.require_idle()?;
        self.verify_config(config)?;
        let socket = wire::open(self.index, config.fd_enabled)?;
        self.channel = Some(Channel {
            socket,
            config: *config,
        });
        self.received.clear();
        Ok(())
    }

    fn close(&mut self) -> Result<(), CanError> {
        self.channel = None;
        self.tx = Tx::Idle;
        self.received.clear();
        Ok(())
    }

    fn state(&self) -> CanBusState {
        if self.channel.is_none() {
            return CanBusState::Closed;
        }
        let Ok(details) = self.details() else {
            return CanBusState::Closed;
        };
        match details.can.state {
            Some(CanState::BusOff) => CanBusState::BusOff,
            Some(CanState::Stopped | CanState::Sleeping) => CanBusState::Closed,
            _ if !details.is_up => CanBusState::Closed,
            Some(CanState::ErrorPassive) => CanBusState::ErrorPassive,
            _ => CanBusState::ErrorActive,
        }
    }

    fn error_counters(&self) -> CanErrorCounters {
        let Some(counters) = self.details().ok().and_then(|d| d.can.berr_counter) else {
            return CanErrorCounters::default();
        };
        CanErrorCounters {
            tx: counters.txerr.min(255) as u8,
            rx: counters.rxerr.min(255) as u8,
        }
    }
}

impl ConfigurableLink for CanLink {
    fn verify_config(&self, config: &CanBusConfig) -> Result<(), CanError> {
        verify(&self.details()?, config)
    }

    fn apply_config(&mut self, config: &CanBusConfig) -> Result<(), CanError> {
        self.channel()?;
        self.open(config)
    }
}

impl CanRxQueues for CanLink {
    fn queue_count(&self) -> usize {
        1
    }

    fn recv_queue(&mut self, queue: CanRxQueueId) -> Result<Option<CanFrame>, CanError> {
        match queue.0 {
            0 => self.recv(),
            _ => Err(CanError::Unsupported),
        }
    }
}

fn matches(filters: &[CanFilter], frame: &CanFrame) -> bool {
    !frame.rtr && filters.iter().any(|filter| filter.matches(frame.id))
}

impl CanFilterBackend for CanLink {
    fn begin(&mut self) {
        self.staged.clear();
    }

    fn add(&mut self, filter: CanFilter) -> Result<(), CanFilterError> {
        if !filter.is_valid() {
            return Err(CanFilterError::InvalidFilter);
        }
        self.staged.push(filter);
        Ok(())
    }

    fn commit(&mut self) -> Result<(), CanFilterError> {
        let filters = self.filters.get_or_insert_default();
        std::mem::swap(filters, &mut self.staged);
        self.received.retain(|frame| matches(filters, frame));
        self.staged.clear();
        Ok(())
    }

    fn abort(&mut self) {
        self.staged.clear();
    }
}
