# commkit-hal-desktop

This crate connects [commkit](https://github.com/commkit-rs/commkit) to desktop serial ports. `enumerate` lists available ports, `DesktopSerial` opens a port as a nonblocking byte stream, and `UartDevice` exposes that stream as UART packets.
