# commkit-hal-desktop

This crate connects [commkit](https://github.com/commkit-rs/commkit) to desktop UART ports and Linux SocketCAN interfaces. `enumerate_interfaces()` lists devices and reports provider errors separately. On Linux, configure the bit rates and bring the interface up before opening `socketcan::CanLink`. Disable the default `socketcan` feature for UART only.
