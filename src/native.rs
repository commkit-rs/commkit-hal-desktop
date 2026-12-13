use crate::SerialIo;
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::{Arc, Mutex, MutexGuard, TryLockError, mpsc};
use std::time::Duration;

pub(crate) const CAPACITY: usize = 4096;

#[derive(Default)]
struct State {
    rx: VecDeque<u8>,
    queued: u32,
    error: Option<io::Error>,
}

enum Command {
    Write(Vec<u8>),
    Clear(mpsc::Sender<io::Result<()>>),
    SetBaud(u32, mpsc::Sender<io::Result<()>>),
}

/// OS I/O runs on a worker. Only open, clear and baud changes wait for control operations.
pub struct NativePort {
    commands: mpsc::SyncSender<Command>,
    state: Arc<Mutex<State>>,
}

impl NativePort {
    pub fn new(port: impl SerialIo + Send + 'static) -> io::Result<Self> {
        let (commands, rx) = mpsc::sync_channel(1);
        let state = Arc::new(Mutex::new(State::default()));
        let shared = state.clone();
        std::thread::Builder::new()
            .name("commkit-uart".into())
            .spawn(move || {
                if let Err(error) = run(port, rx, &shared) {
                    let terminal = if crate::uart::transient(&error) {
                        io::Error::new(io::ErrorKind::BrokenPipe, error)
                    } else {
                        error
                    };
                    shared.lock().unwrap().error = Some(terminal);
                }
            })?;
        Ok(Self { commands, state })
    }

    fn state(&self, receiving: bool) -> io::Result<MutexGuard<'_, State>> {
        let state = self.state.try_lock().map_err(|e| match e {
            TryLockError::WouldBlock => io::ErrorKind::WouldBlock,
            TryLockError::Poisoned(_) => io::ErrorKind::BrokenPipe,
        })?;
        if let Some(error) = &state.error
            && (!receiving || state.rx.is_empty())
        {
            return Err(io::Error::new(error.kind(), error.to_string()));
        }
        Ok(state)
    }
}

fn run(
    mut port: impl SerialIo,
    commands: mpsc::Receiver<Command>,
    shared: &Mutex<State>,
) -> io::Result<()> {
    let mut buf = [0; 1024];
    loop {
        let free = CAPACITY - shared.lock().unwrap().rx.len();
        let count = (port.bytes_to_read()? as usize).min(free).min(buf.len());
        if count != 0 {
            match port.read(&mut buf[..count]) {
                Ok(0) => return Err(io::ErrorKind::UnexpectedEof.into()),
                Ok(n) => shared.lock().unwrap().rx.extend(&buf[..n]),
                Err(e) if crate::uart::transient(&e) => {}
                Err(e) => return Err(e),
            }
        }
        let wait = if count == buf.len() {
            Duration::ZERO
        } else {
            Duration::from_millis(1)
        };
        match commands.recv_timeout(wait) {
            Ok(Command::Write(data)) => {
                port.write_all(&data)?;
                port.flush()?;
                shared.lock().unwrap().queued = 0;
            }
            Ok(Command::SetBaud(baud, reply)) => {
                let _ = reply.send(port.set_baud(baud));
            }
            Ok(Command::Clear(reply)) => {
                let result = port.clear();
                shared.lock().unwrap().rx.clear();
                let _ = reply.send(result);
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => return Ok(()),
        }
    }
}

impl Read for NativePort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.state(true)?.rx.read(buf)
    }
}

impl Write for NativePort {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let mut state = self.state(false)?;
        if state.queued != 0 {
            return Err(io::ErrorKind::WouldBlock.into());
        }
        let n = data.len().min(CAPACITY);
        self.commands
            .try_send(Command::Write(data[..n].to_vec()))
            .map_err(|e| match e {
                mpsc::TrySendError::Full(_) => io::ErrorKind::WouldBlock,
                mpsc::TrySendError::Disconnected(_) => io::ErrorKind::BrokenPipe,
            })?;
        state.queued = n as u32;
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        if self.state(false)?.queued == 0 {
            Ok(())
        } else {
            Err(io::ErrorKind::WouldBlock.into())
        }
    }
}

impl SerialIo for NativePort {
    fn bytes_to_read(&self) -> io::Result<u32> {
        Ok(self.state(true)?.rx.len() as u32)
    }
    fn bytes_to_write(&self) -> io::Result<u32> {
        Ok(self.state(false)?.queued)
    }
    fn set_baud(&mut self, baud: u32) -> io::Result<()> {
        let (tx, rx) = mpsc::channel();
        self.commands
            .send(Command::SetBaud(baud, tx))
            .map_err(|_| io::ErrorKind::BrokenPipe)?;
        rx.recv().map_err(|_| io::ErrorKind::BrokenPipe)?
    }
    fn clear(&self) -> io::Result<()> {
        let (tx, rx) = mpsc::channel();
        self.commands
            .send(Command::Clear(tx))
            .map_err(|_| io::ErrorKind::BrokenPipe)?;
        rx.recv().map_err(|_| io::ErrorKind::BrokenPipe)?
    }
}
