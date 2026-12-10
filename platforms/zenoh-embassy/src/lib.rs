#![cfg_attr(not(test), no_std)]

#[cfg(feature = "net")]
mod net_impl {
    use core::{cell::RefCell, net::SocketAddr};
    use embassy_net::{
        IpAddress, IpEndpoint, Stack,
        tcp::TcpSocket,
        udp::{PacketMetadata, UdpSocket},
    };
    use zenoh_nostd::platform::*;

    pub use crate::{tcp, udp};

    struct BufferPool<T, const MTU: usize, const SOCKS: usize> {
        tx_buffers: [[T; MTU]; SOCKS],
        rx_buffers: [[T; MTU]; SOCKS],
        used: [bool; SOCKS],
    }

    impl<T, const MTU: usize, const SOCKS: usize> BufferPool<T, MTU, SOCKS> {
        fn new(value: T) -> Self
        where
            T: Copy,
        {
            Self {
                tx_buffers: [[value; MTU]; SOCKS],
                rx_buffers: [[value; MTU]; SOCKS],
                used: [false; SOCKS],
            }
        }

        fn allocate(&mut self) -> Option<usize> {
            self.used.iter().position(|&used| !used).inspect(|&idx| {
                self.used[idx] = true;
            })
        }
    }

    pub(crate) trait BufferPoolDrop {
        fn release(&mut self, idx: usize);
    }

    impl<T, const MTU: usize, const SOCKS: usize> BufferPoolDrop for BufferPool<T, MTU, SOCKS> {
        fn release(&mut self, idx: usize) {
            if idx < SOCKS {
                self.used[idx] = false;
            }
        }
    }

    pub struct EmbassyLinkManager<'net, const MTU: usize, const SOCKS: usize> {
        stack: Stack<'net>,
        buffers: RefCell<BufferPool<u8, MTU, SOCKS>>,
        metadatas: RefCell<BufferPool<PacketMetadata, MTU, SOCKS>>,
    }

    impl<'net, const MTU: usize, const SOCKS: usize> EmbassyLinkManager<'net, MTU, SOCKS> {
        pub fn new(stack: Stack<'net>) -> Self {
            Self {
                stack,
                buffers: RefCell::new(BufferPool::new(0)),
                metadatas: RefCell::new(BufferPool::new(PacketMetadata::EMPTY)),
            }
        }

        #[allow(clippy::mut_from_ref)]
        fn allocate_buffers(&self) -> Option<(usize, &mut [u8], &mut [u8])> {
            let idx = self.buffers.borrow_mut().allocate()?;

            // SAFETY: This pool is simple, I should not have made any mistake. The reference will still be valid
            // because Tcp borrows EmbassyLinkManager and so EmbassyLinkManager can't be moved.
            let buffers = unsafe { &mut *self.buffers.as_ptr() };
            let tx = &mut buffers.tx_buffers[idx];
            let rx = &mut buffers.rx_buffers[idx];

            Some((idx, tx, rx))
        }

        #[allow(clippy::mut_from_ref)]
        fn allocate_metadatas(
            &self,
        ) -> Option<(usize, &mut [PacketMetadata], &mut [PacketMetadata])> {
            let idx = self.metadatas.borrow_mut().allocate()?;

            // SAFETY: This pool is simple, I should not have made any mistake. The reference will still be valid
            // because Tcp borrows EmbassyLinkManager and so EmbassyLinkManager can't be moved.
            let buffers = unsafe { &mut *self.metadatas.as_ptr() };
            let tx = &mut buffers.tx_buffers[idx];
            let rx = &mut buffers.rx_buffers[idx];

            Some((idx, tx, rx))
        }
    }

    #[derive(ZLinkInfo, ZLinkTx, ZLinkRx, ZLink)]
    #[zenoh(ZLink = (EmbassyLinkTx<'link>, EmbassyLinkRx<'link>))]
    pub enum EmbassyLink<'net> {
        Tcp(tcp::EmbassyTcpLink<'net>),
        Udp(udp::EmbassyUdpLink<'net>),
    }

    #[derive(ZLinkInfo, ZLinkTx)]
    pub enum EmbassyLinkTx<'link> {
        Tcp(tcp::EmbassyTcpLinkTx<'link>),
        Udp(udp::EmbassyUdpLinkTx<'link>),
    }

    #[derive(ZLinkInfo, ZLinkRx)]
    pub enum EmbassyLinkRx<'link> {
        Tcp(tcp::EmbassyTcpLinkRx<'link>),
        Udp(udp::EmbassyUdpLinkRx<'link>),
    }

    impl<'net, const MTU: usize, const SOCKS: usize> ZLinkManager
        for EmbassyLinkManager<'net, MTU, SOCKS>
    {
        type Link<'a>
            = EmbassyLink<'a>
        where
            Self: 'a;

        async fn connect(
            &self,
            endpoint: Endpoint<'_>,
        ) -> core::result::Result<Self::Link<'_>, LinkError> {
            let protocol = endpoint.protocol();
            let address = endpoint.address();

            match protocol.as_str() {
                "tcp" => {
                    let dst_addr = SocketAddr::try_from(address)?;
                    let (idx, tx, rx) =
                        self.allocate_buffers().ok_or(LinkError::CouldNotConnect)?;
                    let mut socket = TcpSocket::new(self.stack, rx, tx);

                    let address: IpAddress = match dst_addr.ip() {
                        core::net::IpAddr::V4(v4) => IpAddress::Ipv4(v4),
                        core::net::IpAddr::V6(_) => {
                            zenoh::zbail!(LinkError::CouldNotConnect)
                        }
                    };

                    let ip_endpoint = IpEndpoint::new(address, dst_addr.port());

                    socket
                        .connect(ip_endpoint)
                        .await
                        .map_err(|_| LinkError::CouldNotConnect)?;

                    Ok(Self::Link::Tcp(tcp::EmbassyTcpLink::new(
                        socket,
                        MTU as u16,
                        idx,
                        &self.buffers,
                    )))
                }
                "udp" => {
                    let dst_addr = SocketAddr::try_from(address)?;
                    let (idx1, tx, rx) =
                        self.allocate_buffers().ok_or(LinkError::CouldNotConnect)?;

                    let (idx2, tm, rm) = self
                        .allocate_metadatas()
                        .ok_or(LinkError::CouldNotConnect)?;

                    let mut socket = UdpSocket::new(self.stack, rm, rx, tm, tx);
                    socket.bind(0).map_err(|_| LinkError::CouldNotConnect)?;

                    let address: IpAddress = match dst_addr.ip() {
                        core::net::IpAddr::V4(v4) => IpAddress::Ipv4(v4),
                        core::net::IpAddr::V6(_) => {
                            zenoh::zbail!(LinkError::CouldNotConnect)
                        }
                    };

                    let ip_endpoint = IpEndpoint::new(address, dst_addr.port());

                    Ok(Self::Link::Udp(udp::EmbassyUdpLink::new(
                        socket,
                        ip_endpoint.into(),
                        MTU as u16,
                        idx1,
                        &self.buffers,
                        idx2,
                        &self.metadatas,
                    )))
                }
                _ => zenoh::zbail!(LinkError::CouldNotParseProtocol),
            }
        }

        async fn listen(
            &self,
            endpoint: Endpoint<'_>,
        ) -> core::result::Result<Self::Link<'_>, LinkError> {
            let protocol = endpoint.protocol();
            let address = endpoint.address();

            match protocol.as_str() {
                "tcp" => {
                    let src_addr = SocketAddr::try_from(address)?;
                    let (idx, tx, rx) =
                        self.allocate_buffers().ok_or(LinkError::CouldNotConnect)?;
                    let mut socket = TcpSocket::new(self.stack, rx, tx);

                    let address: IpAddress = match src_addr.ip() {
                        core::net::IpAddr::V4(v4) => IpAddress::Ipv4(v4),
                        core::net::IpAddr::V6(_) => {
                            zenoh::zbail!(LinkError::CouldNotConnect)
                        }
                    };

                    let ip_endpoint = IpEndpoint::new(address, src_addr.port());

                    socket
                        .accept(ip_endpoint)
                        .await
                        .map_err(|_| LinkError::CouldNotConnect)?;

                    Ok(Self::Link::Tcp(tcp::EmbassyTcpLink::new(
                        socket,
                        MTU as u16,
                        idx,
                        &self.buffers,
                    )))
                }
                _ => zenoh::zbail!(LinkError::CouldNotParseProtocol),
            }
        }
    }
}

#[cfg(feature = "net")]
pub mod tcp;
#[cfg(feature = "net")]
pub mod udp;
#[cfg(feature = "net")]
pub(crate) use net_impl::BufferPoolDrop;
#[cfg(feature = "net")]
pub use net_impl::{EmbassyLink, EmbassyLinkManager, EmbassyLinkRx, EmbassyLinkTx};

#[cfg(feature = "serial")]
pub mod serial;
#[cfg(feature = "serial")]
pub use serial::{
    EmbassySerialLink, EmbassySerialLinkManager, EmbassySerialLinkRx, EmbassySerialLinkTx,
    SerialPort, serial_buffer_size, serial_mtu_for_buffer,
};

#[cfg(all(feature = "net", feature = "serial"))]
mod hybrid_impl {
    use embassy_net::Stack;
    use embedded_io_async::{Read, Write};
    use zenoh_nostd::platform::*;

    use crate::{
        EmbassyLink, EmbassyLinkManager, EmbassySerialLink, EmbassySerialLinkManager,
        EmbassySerialLinkRx, EmbassySerialLinkTx, tcp, udp,
    };

    /// Combined link manager supporting `tcp/*`, `udp/*` (via `embassy-net`) and
    /// `serial/*` (via async UART).
    pub struct EmbassyHybridLinkManager<
        'net,
        Tx,
        Rx,
        const MTU: usize,
        const SOCKS: usize,
        const SERIAL_BUF: usize,
        const SERIAL_PORTS: usize = 1,
    > {
        net: EmbassyLinkManager<'net, MTU, SOCKS>,
        serial: EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS>,
    }

    impl<
        'net,
        Tx,
        Rx,
        const MTU: usize,
        const SOCKS: usize,
        const SERIAL_BUF: usize,
        const SERIAL_PORTS: usize,
    > EmbassyHybridLinkManager<'net, Tx, Rx, MTU, SOCKS, SERIAL_BUF, SERIAL_PORTS>
    {
        /// Creates a hybrid link manager from an `embassy_net::Stack` and a configured
        /// [`EmbassySerialLinkManager`].
        pub fn new(
            stack: Stack<'net>,
            serial: EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS>,
        ) -> Self {
            Self {
                net: EmbassyLinkManager::new(stack),
                serial,
            }
        }

        /// Returns a reference to the underlying network link manager.
        pub fn net(&self) -> &EmbassyLinkManager<'net, MTU, SOCKS> {
            &self.net
        }

        /// Returns a reference to the underlying serial link manager.
        pub fn serial(&self) -> &EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS> {
            &self.serial
        }

        /// Returns a mutable reference to the underlying serial link manager.
        pub fn serial_mut(
            &mut self,
        ) -> &mut EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS> {
            &mut self.serial
        }
    }

    #[cfg(feature = "esp-hal")]
    impl<
        'net,
        'd,
        const MTU: usize,
        const SOCKS: usize,
        const SERIAL_BUF: usize,
        const SERIAL_PORTS: usize,
    >
        EmbassyHybridLinkManager<
            'net,
            esp_hal::uart::UartTx<'d, esp_hal::Async>,
            esp_hal::uart::UartRx<'d, esp_hal::Async>,
            MTU,
            SOCKS,
            SERIAL_BUF,
            SERIAL_PORTS,
        >
    {
        /// Creates a hybrid link manager from an `embassy_net::Stack` and a single
        /// `esp_hal::uart::Uart` configured in `Async` mode.
        pub fn from_esp_uart(
            stack: Stack<'net>,
            uart: esp_hal::uart::Uart<'d, esp_hal::Async>,
        ) -> Self {
            Self::new(stack, EmbassySerialLinkManager::from_esp_uart(uart))
        }
    }

    #[derive(ZLinkInfo, ZLinkTx, ZLinkRx, ZLink)]
    #[zenoh(ZLink = (EmbassyHybridLinkTx<'link, Tx>, EmbassyHybridLinkRx<'link, Rx>))]
    pub enum EmbassyHybridLink<'a, Tx, Rx>
    where
        Tx: Write,
        Rx: Read,
    {
        Tcp(tcp::EmbassyTcpLink<'a>),
        Udp(udp::EmbassyUdpLink<'a>),
        Serial(EmbassySerialLink<'a, Tx, Rx>),
    }

    #[derive(ZLinkInfo, ZLinkTx)]
    pub enum EmbassyHybridLinkTx<'link, Tx>
    where
        Tx: Write,
    {
        Tcp(tcp::EmbassyTcpLinkTx<'link>),
        Udp(udp::EmbassyUdpLinkTx<'link>),
        Serial(EmbassySerialLinkTx<'link, Tx>),
    }

    #[derive(ZLinkInfo, ZLinkRx)]
    pub enum EmbassyHybridLinkRx<'link, Rx>
    where
        Rx: Read,
    {
        Tcp(tcp::EmbassyTcpLinkRx<'link>),
        Udp(udp::EmbassyUdpLinkRx<'link>),
        Serial(EmbassySerialLinkRx<'link, Rx>),
    }

    impl<
        'net,
        Tx,
        Rx,
        const MTU: usize,
        const SOCKS: usize,
        const SERIAL_BUF: usize,
        const SERIAL_PORTS: usize,
    > ZLinkManager for EmbassyHybridLinkManager<'net, Tx, Rx, MTU, SOCKS, SERIAL_BUF, SERIAL_PORTS>
    where
        Tx: Write,
        Rx: Read,
    {
        type Link<'a>
            = EmbassyHybridLink<'a, Tx, Rx>
        where
            Self: 'a;

        async fn connect(
            &self,
            endpoint: Endpoint<'_>,
        ) -> core::result::Result<Self::Link<'_>, LinkError> {
            match endpoint.protocol().as_str() {
                "tcp" | "udp" => match self.net.connect(endpoint).await? {
                    EmbassyLink::Tcp(link) => Ok(EmbassyHybridLink::Tcp(link)),
                    EmbassyLink::Udp(link) => Ok(EmbassyHybridLink::Udp(link)),
                },
                "serial" => Ok(EmbassyHybridLink::Serial(
                    self.serial.connect(endpoint).await?,
                )),
                _ => zenoh::zbail!(LinkError::CouldNotParseProtocol),
            }
        }

        async fn listen(
            &self,
            endpoint: Endpoint<'_>,
        ) -> core::result::Result<Self::Link<'_>, LinkError> {
            match endpoint.protocol().as_str() {
                "tcp" | "udp" => match self.net.listen(endpoint).await? {
                    EmbassyLink::Tcp(link) => Ok(EmbassyHybridLink::Tcp(link)),
                    EmbassyLink::Udp(link) => Ok(EmbassyHybridLink::Udp(link)),
                },
                "serial" => Ok(EmbassyHybridLink::Serial(
                    self.serial.listen(endpoint).await?,
                )),
                _ => zenoh::zbail!(LinkError::CouldNotParseProtocol),
            }
        }
    }
}

#[cfg(all(feature = "net", feature = "serial"))]
pub use hybrid_impl::{
    EmbassyHybridLink, EmbassyHybridLinkManager, EmbassyHybridLinkRx, EmbassyHybridLinkTx,
};

#[cfg(test)]
mod defmt_test_logger {
    #[defmt::global_logger]
    struct Logger;

    // SAFETY: No-op test logger for host unit tests when `defmt` is enabled.
    unsafe impl defmt::Logger for Logger {
        fn acquire() {}
        unsafe fn flush() {}
        unsafe fn release() {}
        unsafe fn write(_bytes: &[u8]) {}
    }

    defmt::timestamp!("{=u64}", 0);

    #[defmt::panic_handler]
    fn defmt_panic() -> ! {
        core::panic!("defmt panic")
    }
}
