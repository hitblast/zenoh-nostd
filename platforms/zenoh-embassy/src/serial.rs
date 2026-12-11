use core::cell::{RefCell, UnsafeCell};

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Timer};
use embedded_io_async::{Read, Write};
use zenoh_nostd::platform::*;

/// Overhead bytes added before COBS encoding: 1-byte header + 2-byte LE length + 4-byte LE CRC-32.
const FRAME_HEADER_AND_TRAILER_LEN: usize = 7;
const PAYLOAD_OFFSET: usize = 3;

const HDR_DATA: u8 = 0x00;
const I_FLAG: u8 = 0x01;
const A_FLAG: u8 = 0x02;
const R_FLAG: u8 = 0x04;

/// Returns the minimum serial TX/RX buffer size (in bytes) required to frame a
/// Zenoh payload of `mtu` bytes using `z-serial` framing (1-byte header, 2-byte
/// LE length, payload, 4-byte LE CRC-32, COBS encoding, and trailing `0x00` delimiter).
pub const fn serial_buffer_size(mtu: usize) -> usize {
    let raw = mtu + FRAME_HEADER_AND_TRAILER_LEN;
    raw + raw.div_ceil(254) + 1
}

/// Returns the maximum Zenoh payload MTU (in bytes) that fits inside a serial
/// buffer of `buf_len` bytes.
///
/// Panics at compile time if `buf_len < 9` (the minimum size needed for a
/// 0-byte framed message).
pub const fn serial_mtu_for_buffer(buf_len: usize) -> u16 {
    assert!(buf_len >= 9, "serial buffer size must be at least 9 bytes");
    let mut mtu = buf_len - 9;
    if mtu > u16::MAX as usize {
        mtu = u16::MAX as usize;
    }
    while serial_buffer_size(mtu) > buf_len {
        mtu -= 1;
    }
    mtu as u16
}

// Matches `z-serial`'s CRC-32 table (polynomial `0x04C11DB7`, right-shifted).
const CRC32_TABLE: [u32; 256] = {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u32;
        let mut j = 0;
        while j < 8 {
            if crc & 1 != 0 {
                crc = 0x04C1_1DB7 ^ (crc >> 1);
            } else {
                crc >>= 1;
            }
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

fn crc32(data: &[u8]) -> u32 {
    let mut acc = 0xFFFF_FFFFu32;
    for &byte in data {
        acc = (acc >> 8) ^ CRC32_TABLE[((acc & 0xFF) ^ byte as u32) as usize];
    }
    !acc
}

#[derive(Copy, Clone)]
enum BlockState {
    Active { code_idx: usize, code: u8 },
    NeedAfterZero,
    NeedAfterMax,
}

struct CobsEncoder<'a> {
    out: &'a mut [u8],
    pos: usize,
    state: BlockState,
}

impl<'a> CobsEncoder<'a> {
    fn new(out: &'a mut [u8]) -> Result<Self, ()> {
        if out.is_empty() {
            return Err(());
        }
        Ok(Self {
            out,
            pos: 0,
            state: BlockState::NeedAfterZero,
        })
    }

    fn push_byte(&mut self, byte: u8) -> Result<(), ()> {
        let (code_idx, code) = match self.state {
            BlockState::Active { code_idx, code } => (code_idx, code),
            BlockState::NeedAfterZero | BlockState::NeedAfterMax => {
                if self.pos >= self.out.len() {
                    return Err(());
                }
                let idx = self.pos;
                self.pos += 1;
                (idx, 1)
            }
        };

        if byte == 0 {
            self.out[code_idx] = code;
            self.state = BlockState::NeedAfterZero;
        } else {
            if self.pos >= self.out.len() {
                return Err(());
            }
            self.out[self.pos] = byte;
            self.pos += 1;
            let next_code = code + 1;
            if next_code == 0xFF {
                self.out[code_idx] = 0xFF;
                self.state = BlockState::NeedAfterMax;
            } else {
                self.state = BlockState::Active {
                    code_idx,
                    code: next_code,
                };
            }
        }

        Ok(())
    }

    fn push_slice(&mut self, data: &[u8]) -> Result<(), ()> {
        for &byte in data {
            self.push_byte(byte)?;
        }
        Ok(())
    }

    fn finish(self) -> Result<usize, ()> {
        let mut pos = self.pos;
        match self.state {
            BlockState::Active { code_idx, code } => {
                self.out[code_idx] = code;
            }
            BlockState::NeedAfterZero => {
                if pos >= self.out.len() {
                    return Err(());
                }
                self.out[pos] = 0x01;
                pos += 1;
            }
            BlockState::NeedAfterMax => {}
        }

        if pos >= self.out.len() {
            return Err(());
        }
        self.out[pos] = 0x00;
        Ok(pos + 1)
    }
}

fn encode_frame(hdr: u8, payload: &[u8], out: &mut [u8]) -> Result<usize, ()> {
    let Ok(len_u16) = u16::try_from(payload.len()) else {
        return Err(());
    };
    let len_bytes = len_u16.to_le_bytes();
    let checksum = crc32(payload).to_le_bytes();

    let mut encoder = CobsEncoder::new(out)?;
    encoder.push_byte(hdr)?;
    encoder.push_slice(&len_bytes)?;
    encoder.push_slice(payload)?;
    encoder.push_slice(&checksum)?;
    encoder.finish()
}

fn cobs_decode_in_place(buf: &mut [u8]) -> Result<usize, ()> {
    let len = buf.len();
    if len == 0 {
        return Err(());
    }

    let mut read_idx = 0usize;
    let mut write_idx = 0usize;

    while read_idx < len {
        let code = buf[read_idx];
        if code == 0 {
            return Err(());
        }
        read_idx += 1;

        let data_len = (code as usize) - 1;
        if read_idx + data_len > len {
            return Err(());
        }

        for _ in 0..data_len {
            let b = buf[read_idx];
            if b == 0 {
                return Err(());
            }
            buf[write_idx] = b;
            write_idx += 1;
            read_idx += 1;
        }

        if code < 0xFF && read_idx < len {
            buf[write_idx] = 0x00;
            write_idx += 1;
        }
    }

    Ok(write_idx)
}

fn decode_frame_in_place(buf: &mut [u8]) -> Result<(u8, usize), ()> {
    let decoded_len = cobs_decode_in_place(buf)?;
    if decoded_len < FRAME_HEADER_AND_TRAILER_LEN {
        return Err(());
    }

    let hdr = buf[0];
    let payload_len = u16::from_le_bytes([buf[1], buf[2]]) as usize;
    if decoded_len != FRAME_HEADER_AND_TRAILER_LEN + payload_len {
        return Err(());
    }

    let body_end = PAYLOAD_OFFSET + payload_len;
    let expected_crc = crc32(&buf[PAYLOAD_OFFSET..body_end]);
    let received_crc = u32::from_le_bytes([
        buf[body_end],
        buf[body_end + 1],
        buf[body_end + 2],
        buf[body_end + 3],
    ]);

    if expected_crc != received_crc {
        return Err(());
    }

    Ok((hdr, payload_len))
}

/// A pair of asynchronous UART TX and RX halves.
pub struct SerialPort<Tx, Rx> {
    pub tx: Tx,
    pub rx: Rx,
}

impl<Tx, Rx> SerialPort<Tx, Rx> {
    /// Creates a new serial port from independent async TX and RX halves.
    pub fn new(tx: Tx, rx: Rx) -> Self {
        Self { tx, rx }
    }

    /// Consumes the serial port and returns the underlying `(tx, rx)` halves.
    pub fn into_inner(self) -> (Tx, Rx) {
        (self.tx, self.rx)
    }
}

#[cfg(feature = "esp-hal")]
impl<'d>
    SerialPort<esp_hal::uart::UartTx<'d, esp_hal::Async>, esp_hal::uart::UartRx<'d, esp_hal::Async>>
{
    /// Wraps an `esp_hal::uart::Uart` in async mode by splitting it into TX and RX halves.
    pub fn from_esp_uart(uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self {
        let (rx, tx) = uart.split();
        Self { tx, rx }
    }
}

pub(crate) trait SerialPoolDrop<Tx, Rx> {
    fn release(&mut self, idx: usize, port: SerialPort<Tx, Rx>);
}

struct SerialSlot<Tx, Rx> {
    name: Option<&'static str>,
    port: Option<SerialPort<Tx, Rx>>,
    in_use: bool,
}

impl<Tx, Rx> SerialSlot<Tx, Rx> {
    const fn empty() -> Self {
        Self {
            name: None,
            port: None,
            in_use: false,
        }
    }
}

struct SerialPool<Tx, Rx, const PORTS: usize> {
    slots: [SerialSlot<Tx, Rx>; PORTS],
}

impl<Tx, Rx, const PORTS: usize> SerialPoolDrop<Tx, Rx> for SerialPool<Tx, Rx, PORTS> {
    fn release(&mut self, idx: usize, port: SerialPort<Tx, Rx>) {
        if idx < PORTS {
            self.slots[idx].port = Some(port);
            self.slots[idx].in_use = false;
        }
    }
}

struct PoolLease<'a, Tx, Rx> {
    idx: usize,
    pool: &'a RefCell<dyn SerialPoolDrop<Tx, Rx> + 'a>,
}

/// Manages one or more serial UART ports for `zenoh-nostd` without requiring `embassy-net`.
///
/// `BUF` is the size in bytes of the per-port TX and RX framing buffers. Use
/// [`serial_buffer_size`] to compute the exact buffer size for a desired Zenoh MTU.
pub struct EmbassySerialLinkManager<Tx, Rx, const BUF: usize, const PORTS: usize = 1> {
    pool: RefCell<SerialPool<Tx, Rx, PORTS>>,
    tx_buffers: [UnsafeCell<[u8; BUF]>; PORTS],
    rx_buffers: [UnsafeCell<[u8; BUF]>; PORTS],
}

struct SerialAllocation<'a, Tx, Rx> {
    idx: usize,
    port: SerialPort<Tx, Rx>,
    tx_buf: &'a mut [u8],
    rx_buf: &'a mut [u8],
}

impl<Tx, Rx, const BUF: usize, const PORTS: usize> EmbassySerialLinkManager<Tx, Rx, BUF, PORTS> {
    /// Creates an empty serial link manager with capacity for `PORTS` ports.
    pub fn empty() -> Self {
        const {
            assert!(BUF >= 9, "serial buffer size must be at least 9 bytes");
            assert!(PORTS >= 1, "serial link manager must have at least 1 port");
        }

        Self {
            pool: RefCell::new(SerialPool {
                slots: [const { SerialSlot::empty() }; PORTS],
            }),
            tx_buffers: [const { UnsafeCell::new([0u8; BUF]) }; PORTS],
            rx_buffers: [const { UnsafeCell::new([0u8; BUF]) }; PORTS],
        }
    }

    /// Creates a serial link manager containing a single default serial port
    /// that matches any `serial/<address>` endpoint.
    pub fn new(tx: Tx, rx: Rx) -> Self {
        let mut manager = Self::empty();
        let _ = manager.add_port(None, tx, rx);
        manager
    }

    /// Creates a serial link manager with a single named port matching `serial/<name>`.
    pub fn new_named(name: &'static str, tx: Tx, rx: Rx) -> Self {
        let mut manager = Self::empty();
        let _ = manager.add_port(Some(name), tx, rx);
        manager
    }

    /// Registers a serial port in the next free slot.
    ///
    /// When `name` is `Some("uart1")`, it matches `serial/uart1`. When `name` is
    /// `None`, the slot acts as a fallback for any `serial/*` endpoint.
    pub fn add_port(
        &mut self,
        name: Option<&'static str>,
        tx: Tx,
        rx: Rx,
    ) -> core::result::Result<(), LinkError> {
        let pool = self.pool.get_mut();
        let slot = pool
            .slots
            .iter_mut()
            .find(|slot| !slot.in_use && slot.port.is_none())
            .ok_or(LinkError::CouldNotConnect)?;

        slot.name = name;
        slot.port = Some(SerialPort::new(tx, rx));
        Ok(())
    }

    /// Builder-style helper to add a named serial port.
    pub fn with_port(
        mut self,
        name: &'static str,
        tx: Tx,
        rx: Rx,
    ) -> core::result::Result<Self, LinkError> {
        self.add_port(Some(name), tx, rx)?;
        Ok(self)
    }

    /// Returns the Zenoh payload MTU derived from `BUF`.
    pub const fn mtu(&self) -> u16 {
        serial_mtu_for_buffer(BUF)
    }

    #[allow(clippy::mut_from_ref)]
    fn allocate(&self, addr: &str) -> Option<SerialAllocation<'_, Tx, Rx>> {
        let mut pool = self.pool.borrow_mut();

        let idx = pool
            .slots
            .iter()
            .position(|slot| !slot.in_use && slot.port.is_some() && slot.name == Some(addr))
            .or_else(|| {
                pool.slots
                    .iter()
                    .position(|slot| !slot.in_use && slot.port.is_some() && slot.name.is_none())
            })?;

        let port = pool.slots[idx].port.take()?;
        pool.slots[idx].in_use = true;
        drop(pool);

        // SAFETY: `in_use` prevents concurrent allocation of `idx`, and `tx_buffers` /
        // `rx_buffers` are disjoint from `self.pool`.
        let tx_buf = unsafe { &mut *self.tx_buffers[idx].get() };
        let rx_buf = unsafe { &mut *self.rx_buffers[idx].get() };

        Some(SerialAllocation {
            idx,
            port,
            tx_buf,
            rx_buf,
        })
    }
}

#[cfg(feature = "esp-hal")]
impl<'d, const BUF: usize, const PORTS: usize>
    EmbassySerialLinkManager<
        esp_hal::uart::UartTx<'d, esp_hal::Async>,
        esp_hal::uart::UartRx<'d, esp_hal::Async>,
        BUF,
        PORTS,
    >
{
    /// Creates a serial link manager from an `esp_hal::uart::Uart` configured in `Async` mode.
    pub fn from_esp_uart(uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self {
        let (rx, tx) = uart.split();
        Self::new(tx, rx)
    }

    /// Creates a named serial link manager from an `esp_hal::uart::Uart` configured in `Async` mode.
    pub fn from_named_esp_uart(
        name: &'static str,
        uart: esp_hal::uart::Uart<'d, esp_hal::Async>,
    ) -> Self {
        let (rx, tx) = uart.split();
        Self::new_named(name, tx, rx)
    }

    /// Registers an additional `esp_hal::uart::Uart` in `Async` mode.
    pub fn add_esp_uart(
        &mut self,
        name: Option<&'static str>,
        uart: esp_hal::uart::Uart<'d, esp_hal::Async>,
    ) -> core::result::Result<(), LinkError> {
        let (rx, tx) = uart.split();
        self.add_port(name, tx, rx)
    }

    /// Builder-style helper to register a named `esp_hal::uart::Uart` in `Async` mode.
    pub fn with_esp_uart(
        mut self,
        name: &'static str,
        uart: esp_hal::uart::Uart<'d, esp_hal::Async>,
    ) -> core::result::Result<Self, LinkError> {
        self.add_esp_uart(Some(name), uart)?;
        Ok(self)
    }
}

impl<Tx, Rx, const BUF: usize, const PORTS: usize> ZLinkManager
    for EmbassySerialLinkManager<Tx, Rx, BUF, PORTS>
where
    Tx: Write,
    Rx: Read,
{
    type Link<'a>
        = EmbassySerialLink<'a, Tx, Rx>
    where
        Self: 'a;

    async fn connect(
        &self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Self::Link<'_>, LinkError> {
        if endpoint.protocol().as_str() != "serial" {
            zenoh::zbail!(LinkError::CouldNotParseProtocol);
        }

        let alloc = self
            .allocate(endpoint.address().as_str())
            .ok_or(LinkError::CouldNotConnect)?;

        let mut link = EmbassySerialLink::from_pool(
            alloc.port,
            alloc.tx_buf,
            alloc.rx_buf,
            self.mtu(),
            alloc.idx,
            &self.pool,
        );

        zserial_connect(&mut link).await?;
        Ok(link)
    }

    async fn listen(
        &self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Self::Link<'_>, LinkError> {
        if endpoint.protocol().as_str() != "serial" {
            zenoh::zbail!(LinkError::CouldNotParseProtocol);
        }

        let alloc = self
            .allocate(endpoint.address().as_str())
            .ok_or(LinkError::CouldNotListen)?;

        let mut link = EmbassySerialLink::from_pool(
            alloc.port,
            alloc.tx_buf,
            alloc.rx_buf,
            self.mtu(),
            alloc.idx,
            &self.pool,
        );

        zserial_accept(&mut link).await?;
        Ok(link)
    }
}

/// A framed Zenoh serial link over an async UART (`embedded_io_async::{Read, Write}`).
///
/// Frames are encoded using the `z-serial` wire format:
/// `COBS([hdr: u8 | len_le: u16 | payload | crc32_le: u32]) + 0x00`.
pub struct EmbassySerialLink<'a, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    port: Option<SerialPort<Tx, Rx>>,
    tx_buf: &'a mut [u8],
    rx_buf: &'a mut [u8],
    rx_len: usize,
    overflow_discard: bool,
    mtu: u16,
    lease: Option<PoolLease<'a, Tx, Rx>>,
}

impl<'a, Tx, Rx> EmbassySerialLink<'a, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    /// Creates a standalone serial link using caller-provided TX and RX framing buffers.
    pub fn new(tx: Tx, rx: Rx, tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self {
        let min_buf = tx_buf.len().min(rx_buf.len());
        assert!(min_buf >= 9, "serial buffer size must be at least 9 bytes");
        let mtu = compute_mtu_runtime(min_buf);

        Self {
            port: Some(SerialPort::new(tx, rx)),
            tx_buf,
            rx_buf,
            rx_len: 0,
            overflow_discard: false,
            mtu,
            lease: None,
        }
    }

    fn from_pool(
        port: SerialPort<Tx, Rx>,
        tx_buf: &'a mut [u8],
        rx_buf: &'a mut [u8],
        mtu: u16,
        idx: usize,
        pool: &'a RefCell<dyn SerialPoolDrop<Tx, Rx> + 'a>,
    ) -> Self {
        Self {
            port: Some(port),
            tx_buf,
            rx_buf,
            rx_len: 0,
            overflow_discard: false,
            mtu,
            lease: Some(PoolLease { idx, pool }),
        }
    }
}

#[cfg(feature = "esp-hal")]
impl<'a, 'd>
    EmbassySerialLink<
        'a,
        esp_hal::uart::UartTx<'d, esp_hal::Async>,
        esp_hal::uart::UartRx<'d, esp_hal::Async>,
    >
{
    /// Creates a standalone serial link from an `esp_hal::uart::Uart` in `Async` mode.
    pub fn from_esp_uart(
        uart: esp_hal::uart::Uart<'d, esp_hal::Async>,
        tx_buf: &'a mut [u8],
        rx_buf: &'a mut [u8],
    ) -> Self {
        let (rx, tx) = uart.split();
        Self::new(tx, rx, tx_buf, rx_buf)
    }
}

impl<Tx, Rx> Drop for EmbassySerialLink<'_, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    fn drop(&mut self) {
        if let (Some(lease), Some(port)) = (self.lease.take(), self.port.take()) {
            lease.pool.borrow_mut().release(lease.idx, port);
        }
    }
}

/// Transmit half of a split [`EmbassySerialLink`].
pub struct EmbassySerialLinkTx<'link, Tx> {
    tx: &'link mut Tx,
    tx_buf: &'link mut [u8],
    mtu: u16,
}

/// Receive half of a split [`EmbassySerialLink`].
pub struct EmbassySerialLinkRx<'link, Rx> {
    rx: &'link mut Rx,
    rx_buf: &'link mut [u8],
    rx_len: &'link mut usize,
    overflow_discard: &'link mut bool,
    mtu: u16,
}

fn compute_mtu_runtime(buf_len: usize) -> u16 {
    let mut mtu = buf_len.saturating_sub(9).min(u16::MAX as usize);
    while serial_buffer_size(mtu) > buf_len {
        mtu -= 1;
    }
    mtu as u16
}

async fn write_serial_raw_frame<Tx: Write>(
    tx: &mut Tx,
    tx_buf: &mut [u8],
    mtu: u16,
    hdr: u8,
    buffer: &[u8],
) -> core::result::Result<(), LinkError> {
    if buffer.len() > mtu as usize {
        zenoh::error!(
            "Serial TX payload ({} bytes) exceeds MTU ({})",
            buffer.len(),
            mtu
        );
        zenoh::zbail!(LinkError::LinkTxFailed);
    }

    let encoded_len = encode_frame(hdr, buffer, tx_buf).map_err(|_| LinkError::LinkTxFailed)?;

    tx.write_all(&tx_buf[..encoded_len])
        .await
        .map_err(|_| LinkError::LinkTxFailed)?;

    tx.flush().await.map_err(|_| LinkError::LinkTxFailed)?;

    Ok(())
}

async fn write_serial_frame<Tx: Write>(
    tx: &mut Tx,
    tx_buf: &mut [u8],
    mtu: u16,
    buffer: &[u8],
) -> core::result::Result<(), LinkError> {
    write_serial_raw_frame(tx, tx_buf, mtu, HDR_DATA, buffer).await
}

fn consume_rx_bytes(rx_buf: &mut [u8], rx_len: &mut usize, count: usize) {
    let remain = *rx_len - count;
    if remain > 0 {
        rx_buf.copy_within(count..*rx_len, 0);
    }
    *rx_len = remain;
}

async fn read_serial_raw_frame<Rx: Read>(
    rx: &mut Rx,
    rx_buf: &mut [u8],
    rx_len: &mut usize,
    overflow_discard: &mut bool,
    out_buf: &mut [u8],
) -> core::result::Result<(u8, usize), LinkError> {
    loop {
        if let Some(delim_pos) = rx_buf[..*rx_len].iter().position(|&b| b == 0x00) {
            if delim_pos == 0 {
                consume_rx_bytes(rx_buf, rx_len, 1);
                continue;
            }

            let decoded = decode_frame_in_place(&mut rx_buf[..delim_pos]);
            match decoded {
                Ok((hdr, payload_len)) => {
                    if out_buf.len() < payload_len {
                        consume_rx_bytes(rx_buf, rx_len, delim_pos + 1);
                        zenoh::error!(
                            "Serial RX buffer ({} bytes) too small for payload ({} bytes)",
                            out_buf.len(),
                            payload_len
                        );
                        zenoh::zbail!(LinkError::LinkRxFailed);
                    }

                    if payload_len > 0 {
                        out_buf[..payload_len]
                            .copy_from_slice(&rx_buf[PAYLOAD_OFFSET..PAYLOAD_OFFSET + payload_len]);
                    }
                    consume_rx_bytes(rx_buf, rx_len, delim_pos + 1);
                    return Ok((hdr, payload_len));
                }
                Err(()) => {
                    zenoh::warn!("Dropping corrupted serial frame");
                    consume_rx_bytes(rx_buf, rx_len, delim_pos + 1);
                    continue;
                }
            }
        }

        if *rx_len == rx_buf.len() {
            zenoh::warn!("Serial RX frame exceeded buffer size, resynchronizing");
            *rx_len = 0;
            *overflow_discard = true;
        }

        let read_res = rx.read(&mut rx_buf[*rx_len..]).await;
        let n = match read_res {
            Ok(0) => {
                *rx_len = 0;
                *overflow_discard = false;
                zenoh::zbail!(LinkError::LinkRxFailed);
            }
            Ok(n) => n,
            Err(_) => {
                *rx_len = 0;
                *overflow_discard = false;
                zenoh::zbail!(LinkError::LinkRxFailed);
            }
        };

        if *overflow_discard {
            let end = *rx_len + n;
            if let Some(delim_pos) = rx_buf[*rx_len..end].iter().position(|&b| b == 0x00) {
                let start = *rx_len + delim_pos + 1;
                let remain = end - start;
                if remain > 0 {
                    rx_buf.copy_within(start..end, 0);
                }
                *rx_len = remain;
                *overflow_discard = false;
            } else {
                *rx_len = 0;
            }
            continue;
        }

        *rx_len += n;
    }
}

async fn read_serial_frame<Rx: Read>(
    rx: &mut Rx,
    rx_buf: &mut [u8],
    rx_len: &mut usize,
    overflow_discard: &mut bool,
    out_buf: &mut [u8],
) -> core::result::Result<usize, LinkError> {
    loop {
        let (hdr, payload_len) =
            read_serial_raw_frame(rx, rx_buf, rx_len, overflow_discard, out_buf).await?;

        if (hdr & (I_FLAG | R_FLAG)) != 0 {
            zenoh::warn!("Received z-serial control frame (hdr=0x{:02x}) on open link", hdr);
            zenoh::zbail!(LinkError::LinkRxFailed);
        }

        if hdr == HDR_DATA {
            return Ok(payload_len);
        }
    }
}

async fn zserial_connect<Tx: Write, Rx: Read>(
    link: &mut EmbassySerialLink<'_, Tx, Rx>,
) -> core::result::Result<(), LinkError> {
    let port = link.port.as_mut().ok_or(LinkError::CouldNotConnect)?;
    let mut ctrl_buf = [0u8; 0];

    loop {
        write_serial_raw_frame(&mut port.tx, link.tx_buf, link.mtu, I_FLAG, &[])
            .await
            .map_err(|_| LinkError::CouldNotConnect)?;

        match select(
            Timer::after(Duration::from_millis(1000)),
            read_serial_raw_frame(
                &mut port.rx,
                link.rx_buf,
                &mut link.rx_len,
                &mut link.overflow_discard,
                &mut ctrl_buf,
            ),
        )
        .await
        {
            Either::First(()) => continue,
            Either::Second(Ok((hdr, _))) => {
                if (hdr & (I_FLAG | A_FLAG)) == (I_FLAG | A_FLAG) {
                    return Ok(());
                }
                Timer::after(Duration::from_millis(250)).await;
            }
            Either::Second(Err(_)) => {
                Timer::after(Duration::from_millis(250)).await;
            }
        }
    }
}

async fn zserial_accept<Tx: Write, Rx: Read>(
    link: &mut EmbassySerialLink<'_, Tx, Rx>,
) -> core::result::Result<(), LinkError> {
    let port = link.port.as_mut().ok_or(LinkError::CouldNotListen)?;
    let mut ctrl_buf = [0u8; 0];

    loop {
        let (hdr, _) = read_serial_raw_frame(
            &mut port.rx,
            link.rx_buf,
            &mut link.rx_len,
            &mut link.overflow_discard,
            &mut ctrl_buf,
        )
        .await
        .map_err(|_| LinkError::CouldNotListen)?;

        if (hdr & I_FLAG) != 0 {
            write_serial_raw_frame(&mut port.tx, link.tx_buf, link.mtu, I_FLAG | A_FLAG, &[])
                .await
                .map_err(|_| LinkError::CouldNotListen)?;
            return Ok(());
        }
    }
}

impl<Tx, Rx> ZLinkInfo for EmbassySerialLink<'_, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    fn mtu(&self) -> u16 {
        self.mtu
    }

    fn is_streamed(&self) -> bool {
        false
    }
}

impl<Tx> ZLinkInfo for EmbassySerialLinkTx<'_, Tx> {
    fn mtu(&self) -> u16 {
        self.mtu
    }

    fn is_streamed(&self) -> bool {
        false
    }
}

impl<Rx> ZLinkInfo for EmbassySerialLinkRx<'_, Rx> {
    fn mtu(&self) -> u16 {
        self.mtu
    }

    fn is_streamed(&self) -> bool {
        false
    }
}

impl<Tx, Rx> ZLinkTx for EmbassySerialLink<'_, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    async fn write_all(&mut self, buffer: &[u8]) -> core::result::Result<(), LinkError> {
        let port = self.port.as_mut().ok_or(LinkError::LinkTxFailed)?;
        write_serial_frame(&mut port.tx, self.tx_buf, self.mtu, buffer).await
    }
}

impl<Tx> ZLinkTx for EmbassySerialLinkTx<'_, Tx>
where
    Tx: Write,
{
    async fn write_all(&mut self, buffer: &[u8]) -> core::result::Result<(), LinkError> {
        write_serial_frame(self.tx, self.tx_buf, self.mtu, buffer).await
    }
}

impl<Tx, Rx> ZLinkRx for EmbassySerialLink<'_, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    async fn read(&mut self, buffer: &mut [u8]) -> core::result::Result<usize, LinkError> {
        let port = self.port.as_mut().ok_or(LinkError::LinkRxFailed)?;
        read_serial_frame(
            &mut port.rx,
            self.rx_buf,
            &mut self.rx_len,
            &mut self.overflow_discard,
            buffer,
        )
        .await
    }

    async fn read_exact(&mut self, buffer: &mut [u8]) -> core::result::Result<(), LinkError> {
        let n = self.read(buffer).await?;
        if n != buffer.len() {
            zenoh::zbail!(LinkError::LinkRxFailed);
        }
        Ok(())
    }
}

impl<Rx> ZLinkRx for EmbassySerialLinkRx<'_, Rx>
where
    Rx: Read,
{
    async fn read(&mut self, buffer: &mut [u8]) -> core::result::Result<usize, LinkError> {
        read_serial_frame(
            self.rx,
            self.rx_buf,
            self.rx_len,
            self.overflow_discard,
            buffer,
        )
        .await
    }

    async fn read_exact(&mut self, buffer: &mut [u8]) -> core::result::Result<(), LinkError> {
        let n = self.read(buffer).await?;
        if n != buffer.len() {
            zenoh::zbail!(LinkError::LinkRxFailed);
        }
        Ok(())
    }
}

impl<Tx, Rx> ZLink for EmbassySerialLink<'_, Tx, Rx>
where
    Tx: Write,
    Rx: Read,
{
    type Tx<'link>
        = EmbassySerialLinkTx<'link, Tx>
    where
        Self: 'link;

    type Rx<'link>
        = EmbassySerialLinkRx<'link, Rx>
    where
        Self: 'link;

    fn split(&mut self) -> (Self::Tx<'_>, Self::Rx<'_>) {
        let port = self.port.as_mut().expect("serial link already released");
        (
            EmbassySerialLinkTx {
                tx: &mut port.tx,
                tx_buf: self.tx_buf,
                mtu: self.mtu,
            },
            EmbassySerialLinkRx {
                rx: &mut port.rx,
                rx_buf: self.rx_buf,
                rx_len: &mut self.rx_len,
                overflow_discard: &mut self.overflow_discard,
                mtu: self.mtu,
            },
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate alloc;

    use alloc::{boxed::Box, collections::VecDeque, rc::Rc, vec};
    use core::{
        cell::RefCell,
        convert::Infallible,
        future::poll_fn,
        task::{Poll, Waker},
    };
    use embassy_executor::Executor;
    use embassy_futures::{
        block_on,
        join::join,
        select::{Either, select},
    };
    use embassy_sync::{blocking_mutex::raw::NoopRawMutex, channel::Channel};
    use zenoh_nostd::session::{
        __StaticCell, FixedCapacityGetCallbacks, FixedCapacityQueryableCallbacks,
        FixedCapacitySample, FixedCapacitySubCallbacks, Resources, Session, StaticSessionBuilder,
        TransportLinkManager, ZSessionConfig, zenoh as zsession,
    };

    use super::*;

    struct PipeQueue {
        bytes: VecDeque<u8>,
        waker: Option<Waker>,
        closed: bool,
        max_read_chunk: usize,
    }

    #[derive(Clone)]
    struct MockPipeWriter {
        inner: Rc<RefCell<PipeQueue>>,
    }

    #[derive(Clone)]
    struct MockPipeReader {
        inner: Rc<RefCell<PipeQueue>>,
    }

    fn mock_pipe(max_read_chunk: usize) -> (MockPipeWriter, MockPipeReader) {
        let inner = Rc::new(RefCell::new(PipeQueue {
            bytes: VecDeque::new(),
            waker: None,
            closed: false,
            max_read_chunk,
        }));
        (
            MockPipeWriter {
                inner: inner.clone(),
            },
            MockPipeReader { inner },
        )
    }

    impl MockPipeWriter {
        fn push_raw(&self, data: &[u8]) {
            let mut q = self.inner.borrow_mut();
            q.bytes.extend(data);
            if let Some(w) = q.waker.take() {
                w.wake();
            }
        }
    }

    impl embedded_io_async::ErrorType for MockPipeWriter {
        type Error = Infallible;
    }

    impl embedded_io_async::ErrorType for MockPipeReader {
        type Error = Infallible;
    }

    impl embedded_io_async::Write for MockPipeWriter {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            self.push_raw(buf);
            Ok(buf.len())
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    impl embedded_io_async::Read for MockPipeReader {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            if buf.is_empty() {
                return Ok(0);
            }
            poll_fn(|cx| {
                let mut q = self.inner.borrow_mut();
                if !q.bytes.is_empty() {
                    let count = buf.len().min(q.bytes.len()).min(q.max_read_chunk);
                    for dst in &mut buf[..count] {
                        *dst = q.bytes.pop_front().unwrap();
                    }
                    return Poll::Ready(Ok(count));
                }
                if q.closed {
                    return Poll::Ready(Ok(0));
                }
                q.waker = Some(cx.waker().clone());
                Poll::Pending
            })
            .await
        }
    }

    #[test]
    fn crc32_and_zserial_wire_vectors() {
        assert_eq!(crc32(&[]), 0x0000_0000);
        assert_eq!(crc32(&[0x00, 0x11, 0x00]), 0xF975_EC73);
        assert_eq!(crc32(&[0x11, 0x22, 0x00, 0x33]), 0xFB6D_038D);

        let mut wire = [0u8; 32];
        let n1 = encode_frame(HDR_DATA, &[0x00, 0x11, 0x00], &mut wire).unwrap();
        assert_eq!(
            &wire[..n1],
            &[0x01, 0x02, 0x03, 0x01, 0x02, 0x11, 0x05, 0x73, 0xEC, 0x75, 0xF9, 0x00]
        );

        let n2 = encode_frame(HDR_DATA, &[0x11, 0x22, 0x00, 0x33], &mut wire).unwrap();
        assert_eq!(
            &wire[..n2],
            &[0x01, 0x02, 0x04, 0x03, 0x11, 0x22, 0x06, 0x33, 0x8D, 0x03, 0x6D, 0xFB, 0x00]
        );
    }

    #[test]
    fn buffer_sizing_and_worst_case_cobs_roundtrip() {
        for mtu in [0usize, 1, 16, 247, 248, 249, 250, 502, 512, 1024] {
            let buf_size = serial_buffer_size(mtu);
            assert_eq!(serial_mtu_for_buffer(buf_size) as usize, mtu);

            // Worst-case 1: all non-zero bytes (0xAA)
            let payload_nonzero = vec![0xAAu8; mtu];
            let mut wire = vec![0u8; buf_size];
            let n = encode_frame(HDR_DATA, &payload_nonzero, &mut wire).unwrap();
            assert!(n <= buf_size);
            assert_eq!(wire[n - 1], 0x00);
            assert!(!wire[..n - 1].contains(&0x00));
            let (hdr, decoded_len) = decode_frame_in_place(&mut wire[..n - 1]).unwrap();
            assert_eq!(hdr, HDR_DATA);
            assert_eq!(decoded_len, mtu);
            assert_eq!(
                &wire[PAYLOAD_OFFSET..PAYLOAD_OFFSET + decoded_len],
                &payload_nonzero[..]
            );

            // Worst-case 2: all zero bytes (0x00)
            let payload_zero = vec![0x00u8; mtu];
            let n = encode_frame(HDR_DATA, &payload_zero, &mut wire).unwrap();
            assert!(n <= buf_size);
            assert_eq!(wire[n - 1], 0x00);
            assert!(!wire[..n - 1].contains(&0x00));
            let (hdr, decoded_len) = decode_frame_in_place(&mut wire[..n - 1]).unwrap();
            assert_eq!(hdr, HDR_DATA);
            assert_eq!(decoded_len, mtu);
            assert_eq!(
                &wire[PAYLOAD_OFFSET..PAYLOAD_OFFSET + decoded_len],
                &payload_zero[..]
            );
        }
    }

    #[test]
    fn corrupted_frames_are_rejected() {
        let mut wire = [0u8; 64];
        let payload = b"hello zenoh";
        let n = encode_frame(HDR_DATA, payload, &mut wire).unwrap();

        // Flip a bit in the encoded payload body
        let mut bad_crc = wire;
        bad_crc[3] ^= 0x01;
        assert!(decode_frame_in_place(&mut bad_crc[..n - 1]).is_err());

        // Truncate frame
        assert!(decode_frame_in_place(&mut wire[..n - 3]).is_err());

        // Unexpected zero inside COBS body
        let mut bad_zero = wire;
        bad_zero[2] = 0x00;
        assert!(decode_frame_in_place(&mut bad_zero[..n - 1]).is_err());
    }

    #[test]
    fn serial_link_handles_chunking_noise_and_overflow() {
        block_on(async {
            let (tx_w, rx_r) = mock_pipe(3); // Force fragmented 3-byte UART FIFO chunks
            let (dummy_w, dummy_r) = mock_pipe(64);
            let _ = dummy_r;

            let mut tx_buf_a = [0u8; 128];
            let mut rx_buf_a = [0u8; 128];
            let mut tx_buf_b = [0u8; 128];
            let mut rx_buf_b = [0u8; 128];

            let mut link_a =
                EmbassySerialLink::new(tx_w.clone(), dummy_r, &mut tx_buf_a, &mut rx_buf_a);
            let mut link_b = EmbassySerialLink::new(dummy_w, rx_r, &mut tx_buf_b, &mut rx_buf_b);

            // Inject leading zero delimiters, corrupted noise frame, and an oversized frame (>128 bytes)
            tx_w.push_raw(&[0x00, 0x00]);
            tx_w.push_raw(&[0x05, 0x11, 0x22, 0x33, 0x44, 0x00]); // corrupt frame
            let oversized = vec![0x42u8; 200];
            tx_w.push_raw(&oversized);
            tx_w.push_raw(&[0x00]); // delimiter ending the oversized frame

            // Send two valid back-to-back frames
            let msg1 = b"first-frame";
            let msg2 = b"\x00second\x00frame\x00";
            link_a.write_all(msg1).await.unwrap();
            link_a.write_all(msg2).await.unwrap();

            let mut out = [0u8; 128];
            let n1 = link_b.read(&mut out).await.unwrap();
            assert_eq!(&out[..n1], msg1);

            let n2 = link_b.read(&mut out).await.unwrap();
            assert_eq!(&out[..n2], msg2);
        });
    }

    #[embassy_executor::task]
    async fn manager_routing_task(tx: std::sync::mpsc::Sender<()>) {
        let (a_tx, b_rx) = mock_pipe(64);
        let (b_tx, a_rx) = mock_pipe(64);
        let (unused_tx, unused_rx) = mock_pipe(64);

        let manager_a = EmbassySerialLinkManager::<_, _, 128, 2>::empty()
            .with_port("uart1", a_tx, a_rx)
            .unwrap()
            .with_port("uart2", unused_tx, unused_rx)
            .unwrap();
        let manager_b = EmbassySerialLinkManager::<_, _, 128, 1>::empty()
            .with_port("uart1", b_tx, b_rx)
            .unwrap();

        let ep1 = Endpoint::try_from("serial/uart1").unwrap();
        let ep3 = Endpoint::try_from("serial/uart3").unwrap();
        let tcp_ep = Endpoint::try_from("tcp/127.0.0.1:7447").unwrap();

        // Non-serial protocol rejected
        assert!(manager_a.connect(tcp_ep).await.is_err());
        // Unknown port name rejected when no wildcard slot exists
        assert!(manager_a.connect(ep3).await.is_err());

        {
            let (la, lb) = join(manager_a.listen(ep1.clone()), manager_b.connect(ep1.clone())).await;
            let mut la = la.unwrap();
            let mut lb = lb.unwrap();

            // Already leased port cannot be leased twice concurrently
            assert!(manager_a.listen(ep1.clone()).await.is_err());

            la.write_all(b"ping").await.unwrap();
            let mut buf = [0u8; 64];
            let n = lb.read(&mut buf).await.unwrap();
            assert_eq!(&buf[..n], b"ping");
        }

        // After dropping la and lb, both ports are released and reusable
        let (la_again, lb_again) = join(manager_a.listen(ep1.clone()), manager_b.connect(ep1)).await;
        assert!(la_again.is_ok());
        assert!(lb_again.is_ok());

        let _ = tx.send(());
    }

    #[test]
    fn manager_port_release_and_named_routing() {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let executor = Box::leak(Box::new(Executor::new()));
            executor.run(|spawner| {
                spawner.must_spawn(manager_routing_task(tx));
            });
        });

        rx.recv_timeout(std::time::Duration::from_secs(5))
            .expect("manager routing test timed out");
    }

    struct TestSessionConfig<const BUF: usize> {
        transports:
            TransportLinkManager<EmbassySerialLinkManager<MockPipeWriter, MockPipeReader, BUF, 1>>,
    }

    impl<const BUF: usize> ZSessionConfig for TestSessionConfig<BUF> {
        type Buff = [u8; 512];
        type LinkManager = EmbassySerialLinkManager<MockPipeWriter, MockPipeReader, BUF, 1>;
        type SubCallbacks<'res> = FixedCapacitySubCallbacks<
            'res,
            4,
            zsession::storage::RawOrBox<64>,
            zsession::storage::RawOrBox<512>,
        >;
        type GetCallbacks<'res> = FixedCapacityGetCallbacks<
            'res,
            4,
            zsession::storage::RawOrBox<1>,
            zsession::storage::RawOrBox<32>,
        >;
        type QueryableCallbacks<'res> = FixedCapacityQueryableCallbacks<
            'res,
            Self,
            4,
            zsession::storage::RawOrBox<32>,
            zsession::storage::RawOrBox<512>,
        >;

        fn transports(&self) -> &TransportLinkManager<Self::LinkManager> {
            &self.transports
        }

        fn buff(&self) -> Self::Buff {
            [0u8; 512]
        }
    }

    #[embassy_executor::task]
    async fn serial_pubsub_task(tx: std::sync::mpsc::Sender<Result<(), &'static str>>) {
        const BUF: usize = serial_buffer_size(512);

        let (a_tx, b_rx) = mock_pipe(17);
        let (b_tx, a_rx) = mock_pipe(13);

        let cfg_listener: &'static _ = Box::leak(Box::new(TestSessionConfig::<BUF> {
            transports: TransportLinkManager::from(EmbassySerialLinkManager::new(a_tx, a_rx)),
        }));
        let cfg_connector: &'static _ = Box::leak(Box::new(TestSessionConfig::<BUF> {
            transports: TransportLinkManager::from(EmbassySerialLinkManager::new(b_tx, b_rx)),
        }));

        let channel: &'static _ = Box::leak(Box::new(Channel::<
            NoopRawMutex,
            FixedCapacitySample<64, 128>,
            4,
        >::new()));
        let res_a: &'static mut _ = Box::leak(Box::new(Resources::default()));
        let res_b: &'static mut _ = Box::leak(Box::new(Resources::default()));
        let cell_a: &'static _ = Box::leak(Box::new(__StaticCell::<
            Session<'static, TestSessionConfig<BUF>>,
        >::new()));
        let cell_b: &'static _ = Box::leak(Box::new(__StaticCell::<
            Session<'static, TestSessionConfig<BUF>>,
        >::new()));

        let endpoint = Endpoint::try_from("serial/uart1").unwrap();
        let listener_builder = StaticSessionBuilder::new(res_a, cfg_listener, cell_a);
        let connector_builder = StaticSessionBuilder::new(res_b, cfg_connector, cell_b);

        let (res_listener, res_connector) = join(
            listener_builder.listen(endpoint.clone()),
            connector_builder.connect(endpoint),
        )
        .await;

        let session_a = match res_listener {
            Ok(s) => s,
            Err(_) => {
                let _ = tx.send(Err("listener failed to open"));
                return;
            }
        };
        let session_b = match res_connector {
            Ok(s) => s,
            Err(_) => {
                let _ = tx.send(Err("connector failed to open"));
                return;
            }
        };

        let subscriber = session_a
            .declare_subscriber(zsession::keyexpr::new("demo/serial/**").unwrap())
            .channel(channel.dyn_sender(), channel.dyn_receiver())
            .finish()
            .await
            .unwrap();

        let ke = zsession::keyexpr::new("demo/serial/test").unwrap();
        let payload = b"hello-uart-zenoh";

        let run_both = join(session_a.run(), session_b.run());
        let app = async {
            session_b.put(ke, payload).finish().await.unwrap();
            let sample = subscriber.recv().await.unwrap();
            if sample.keyexpr().as_str() != "demo/serial/test" || sample.payload() != payload {
                let _ = tx.send(Err("received sample mismatch"));
                return;
            }
            let _ = tx.send(Ok(()));
        };

        if let Either::First(_) = select(run_both, app).await {
            let _ = tx.send(Err("session drivers exited unexpectedly"));
        }
    }

    #[test]
    fn serial_read_is_cancellation_safe_across_select() {
        block_on(async {
            let (tx_w, rx_r) = mock_pipe(4);
            let (dummy_w, dummy_r) = mock_pipe(64);
            let _ = dummy_w;

            let mut tx_buf = [0u8; 128];
            let mut rx_buf = [0u8; 128];
            let mut link = EmbassySerialLink::new(tx_w.clone(), dummy_r, &mut tx_buf, &mut rx_buf);

            let mut rx_tx_buf = [0u8; 128];
            let mut rx_rx_buf = [0u8; 128];
            let mut rx_link = EmbassySerialLink::new(dummy_w, rx_r, &mut rx_tx_buf, &mut rx_rx_buf);

            let mut wire = [0u8; 128];
            let payload = b"split-across-select-cancellation";
            let n = encode_frame(HDR_DATA, payload, &mut wire).unwrap();

            // Deliver only the first half of the COBS frame
            let split_at = n / 2;
            tx_w.push_raw(&wire[..split_at]);

            let mut out = [0u8; 128];
            // Simulate Driver::run cancelling rx.recv() when a timer fires before the rest arrives
            let first_attempt = select(rx_link.read(&mut out), core::future::ready(())).await;
            assert!(matches!(first_attempt, Either::Second(())));

            // Now deliver the second half of the frame and resume reading
            tx_w.push_raw(&wire[split_at..n]);
            let read_len = rx_link.read(&mut out).await.unwrap();
            assert_eq!(&out[..read_len], payload);

            // Also verify link still works cleanly afterwards
            link.write_all(b"after").await.unwrap();
        });
    }

    #[test]
    fn zenoh_session_pubsub_over_serial_uart() {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let executor = Box::leak(Box::new(Executor::new()));
            executor.run(|spawner| {
                spawner.must_spawn(serial_pubsub_task(tx));
            });
        });

        let res = rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .expect("serial pub/sub test timed out");
        assert_eq!(res, Ok(()));
    }
}
