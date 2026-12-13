use commkit::{ByteTransfer, DataLink, ReadStream, WriteStream};
use commkit_hal_desktop::{DesktopSerial, SerialIo, SerialStream, UartLink};
use commkit_link_uart::{DataBits, StopBits, TrackedUart, UartConfig, UartError, UartPacket};
use std::io::{self, Read, Write};
#[derive(Default)]
struct Mock {
    tx: Vec<u8>,
    rx: io::Cursor<Vec<u8>>,
    queued: u32,
    fail: bool,
    flush_timeout: bool,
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
        if self.flush_timeout {
            return Err(io::ErrorKind::TimedOut.into());
        }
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
fn cancelled_packet_only_drains_the_written_prefix() {
    let mut link = UartLink::<_, 8>::new(Mock {
        queued: 1,
        ..Default::default()
    })
    .unwrap();
    link.send(&UartPacket::new(&[1, 2, 3, 4]).unwrap()).unwrap();
    assert!(!TrackedUart::poll_tx(&mut link).unwrap());
    link.cancel_tx();
    assert!(!link.drained());
    link.inner().queued = 0;
    assert!(link.drained());
    assert_eq!(link.inner().tx, [1, 2]);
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

#[test]
fn stream_can_inspect_and_consume_a_prefix_without_losing_the_suffix() {
    let mut stream = SerialStream::new(Mock {
        rx: io::Cursor::new(vec![1, 2, 3, 4]),
        ..Default::default()
    });
    assert_eq!(stream.available(), 4);
    stream.poll_rx().unwrap();
    assert_eq!(stream.peek(), &[1, 2, 3, 4]);
    assert_eq!(stream.consume(1), 1);
    let mut out = [0; 2];
    assert_eq!(stream.read(&mut out), Ok(2));
    assert_eq!(out, [2, 3]);
    assert_eq!(stream.peek(), &[4]);
    assert_eq!(stream.consume(5), 1);
    assert_eq!(stream.read(&mut out), Ok(0));
}

#[test]
fn worker_keeps_polls_nonblocking_until_driver_flush_finishes() {
    use std::{
        sync::mpsc,
        thread,
        time::{Duration, Instant},
    };
    struct SlowPort {
        started: mpsc::Sender<Vec<u8>>,
        resume: mpsc::Receiver<()>,
        bytes: Vec<u8>,
        reply: io::Cursor<Vec<u8>>,
    }
    impl SerialIo for SlowPort {
        fn bytes_to_read(&self) -> io::Result<u32> {
            Ok((self.reply.get_ref().len() as u64 - self.reply.position()) as u32)
        }
        fn bytes_to_write(&self) -> io::Result<u32> {
            Ok(0)
        }
        fn clear(&self) -> io::Result<()> {
            Ok(())
        }
    }
    impl Read for SlowPort {
        fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
            self.reply.read(out)
        }
    }
    impl Write for SlowPort {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.bytes.push(bytes[0]);
            Ok(1)
        }
        fn flush(&mut self) -> io::Result<()> {
            self.started.send(self.bytes.clone()).unwrap();
            self.resume
                .recv_timeout(Duration::from_secs(3))
                .map_err(|_| io::ErrorKind::TimedOut)?;
            self.reply = io::Cursor::new(vec![0x51, 1]);
            Ok(())
        }
    }

    let (started, flushed) = mpsc::channel();
    let (resume, wait) = mpsc::channel();
    let mut stream = DesktopSerial::from_port(SlowPort {
        started,
        resume: wait,
        bytes: vec![],
        reply: io::Cursor::default(),
    })
    .unwrap();
    stream.clear().unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while stream.write(&[0x11, 1]).unwrap() == 0 {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    assert_eq!(
        flushed.recv_timeout(Duration::from_secs(2)).unwrap(),
        [0x11, 1]
    );
    assert_eq!(stream.write(&[2]), Ok(0));
    assert_eq!(stream.poll_drain(), Ok(false));
    let mut reply = [0; 2];
    assert_eq!(stream.read(&mut reply), Ok(0));
    resume.send(()).unwrap();
    while stream.read(&mut reply).unwrap() == 0 {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    assert_eq!(reply, [0x51, 1]);
    while !stream.poll_drain().unwrap() {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
}

#[test]
fn terminal_worker_timeout_reaches_the_packet_caller_as_a_disconnect() {
    use std::time::{Duration, Instant};
    let stream = DesktopSerial::from_port(Mock {
        flush_timeout: true,
        ..Default::default()
    })
    .unwrap();
    let mut device = stream.into_link::<16>().unwrap();
    device.clear().unwrap();
    device
        .send_packet(&UartPacket::new(&[1, 2, 3]).unwrap())
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        match device.poll_tx() {
            Ok(false) => {
                assert!(Instant::now() < deadline);
                std::thread::yield_now();
            }
            Ok(true) => panic!("reported completion after failed flush"),
            Err(error) => {
                assert_eq!(error.kind(), io::ErrorKind::BrokenPipe);
                break;
            }
        }
    }
    assert_eq!(
        device.receive_packet().unwrap_err().kind(),
        io::ErrorKind::BrokenPipe
    );
}
