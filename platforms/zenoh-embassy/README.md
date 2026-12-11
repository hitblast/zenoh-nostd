# `zenoh-embassy`

Embassy (`#![no_std]`, `no_alloc`) transport link implementations for [`zenoh-nostd`](../../crates/zenoh-nostd), supporting:

- **TCP & UDP** over `embassy-net` (`net` feature)
- **Serial over UART** with `z-serial` framing (`serial` feature) and `esp-hal` integration (`esp-hal` feature)
- **Hybrid Net + Serial** bridging (`net` + `serial` features)

---

## Cargo Features

| Feature   | Default | Description                                                                                                                                          |
| --------- | ------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| `net`     | Yes     | Enables `EmbassyLinkManager`, `EmbassyLink`, `tcp`, and `udp` over `embassy-net`.                                                                    |
| `serial`  | Yes     | Enables `EmbassySerialLinkManager`, `EmbassySerialLink`, and `serial` framing over `embedded_io_async::{Read, Write}` (works without `embassy-net`). |
| `esp-hal` | No      | Implies `serial` and adds convenience constructors for `esp_hal::uart::Uart<'d, Async>` (`from_esp_uart`, `with_esp_uart`, etc.).                    |
| `defmt`   | No      | Forwards `defmt` logging/formatting support to `zenoh-nostd`, `embedded-io-async`, and optional dependencies.                                        |

For serial-only targets (no Wi-Fi / no `embassy-net`):

```toml
[dependencies]
zenoh-embassy = { path = "platforms/zenoh-embassy", default-features = false, features = ["esp-hal", "defmt"] }
```

---

## Serial Wire Format (`z-serial`)

`EmbassySerialLink` is a message-framed (`is_streamed() == false`) link implementing the `z-serial` framing protocol (`z-serial 0.3.1`) so `zenoh-nostd` nodes can communicate over UART with another `zenoh-nostd` device, `zenoh-pico`, or `zenohd`:

```text
+------------+-------------------+-------------------+--------------------+
| hdr (1 B)  | len (2 B, u16 LE) | Zenoh Payload (N) | CRC-32 (4 B, LE)   |
+------------+-------------------+-------------------+--------------------+
                                    |
                                    v  COBS encode (eliminates all 0x00)
+----------------------------------------------------------+--------------+
| COBS-encoded frame                                       | 0x00 (delim) |
+----------------------------------------------------------+--------------+
```

- **Link Handshake:** `connect()` sends empty frames with `I` (`0x01`) until `listen()` responds with `I | A` (`0x03`), matching `z-serial`.
- **Checksum:** `z-serial` CRC-32 (polynomial `0x04C11DB7`, right-shifted, init `0xFFFFFFFF`, final XOR `0xFFFFFFFF`), computed over the payload bytes.
- **Resynchronization:** Empty `0x00` frames are skipped; frames failing COBS decoding, length verification, or CRC-32 verification are dropped; oversized frames (> `BUF`) discard bytes until the next `0x00` delimiter.
- **Cancellation Safety:** Incoming bytes are buffered in `EmbassySerialLink` / `EmbassySerialLinkRx` state across `.await` points, preserving partial frames if `zenoh-nostd`'s `Driver::run` `select3` keepalive timer cancels a pending `read()` mid-frame.
- **Resource Reuse:** When an `EmbassySerialLink` leased from `EmbassySerialLinkManager` is dropped, the underlying `(Tx, Rx)` port and buffers are returned to the pool automatically.

---

## API Reference

### Buffer Sizing Helpers

#### `pub const fn serial_buffer_size(mtu: usize) -> usize`

Computes the exact TX/RX buffer size (in bytes) required to frame a Zenoh payload of `mtu` bytes (accounting for the 1-byte header, 2-byte length, 4-byte CRC-32, worst-case COBS overhead, and trailing `0x00` delimiter).

#### `pub const fn serial_mtu_for_buffer(buf_len: usize) -> u16`

Computes the maximum Zenoh payload MTU that fits inside a `buf_len`-byte serial buffer. Panics at compile time if `buf_len < 9`.

> **Tip:** Match `BUF` to your `ZSessionConfig::Buff` size using `const SERIAL_BUF: usize = zenoh_embassy::serial_buffer_size(BUFF_SIZE);` (for example, `serial_buffer_size(512) == 523`).

---

### `SerialPort<Tx, Rx>`

Thin wrapper holding the independent async transmit and receive halves:

- `pub tx: Tx`
- `pub rx: Rx`
- `pub fn new(tx: Tx, rx: Rx) -> Self`
- `pub fn into_inner(self) -> (Tx, Rx)`
- `#[cfg(feature = "esp-hal")] pub fn from_esp_uart(uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self`

---

### `EmbassySerialLinkManager<Tx, Rx, const BUF: usize, const PORTS: usize = 1>`

Implements `zenoh_nostd::platform::ZLinkManager` for `"serial/<address>"` endpoints without requiring `embassy-net`.

#### Constructors and Port Registration

- `pub fn empty() -> Self` — Creates a manager with `PORTS` empty slots (`BUF >= 8`, `PORTS >= 1`).
- `pub fn new(tx: Tx, rx: Rx) -> Self` — Registers a single default (wildcard) port matching any `serial/*` endpoint.
- `pub fn new_named(name: &'static str, tx: Tx, rx: Rx) -> Self` — Registers a single port matching `serial/<name>`.
- `pub fn add_port(&mut self, name: Option<&'static str>, tx: Tx, rx: Rx) -> Result<(), LinkError>` — Adds a port (`Some(name)` for exact endpoint matching, or `None` as a wildcard fallback).
- `pub fn with_port(self, name: &'static str, tx: Tx, rx: Rx) -> Result<Self, LinkError>` — Builder-style named port registration.
- `pub const fn mtu(&self) -> u16` — Returns `serial_mtu_for_buffer(BUF)`.

#### `esp-hal` Convenience Methods (`feature = "esp-hal"`)

- `pub fn from_esp_uart(uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self`
- `pub fn from_named_esp_uart(name: &'static str, uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self`
- `pub fn add_esp_uart(&mut self, name: Option<&'static str>, uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Result<(), LinkError>`
- `pub fn with_esp_uart(self, name: &'static str, uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Result<Self, LinkError>`

#### `ZLinkManager` Behavior

- `connect(endpoint)` / `listen(endpoint)`:
  - Rejects non-`serial` schemes with `LinkError::CouldNotParseProtocol`.
  - Matches `endpoint.address()` against named ports first, then falls back to an unnamed (`None`) port.
  - Returns `LinkError::CouldNotConnect` (in `connect`) or `LinkError::CouldNotListen` (in `listen`) if no matching free port is available.

---

### `EmbassySerialLink<'a, Tx, Rx>`

Implements `ZLinkInfo`, `ZLinkTx`, `ZLinkRx`, `ZLink`, and `Drop`:

- `pub fn new(tx: Tx, rx: Rx, tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self` — Creates a standalone link with caller-owned framing buffers (`tx_buf.len().min(rx_buf.len()) >= 8`).
- `#[cfg(feature = "esp-hal")] pub fn from_esp_uart(uart: esp_hal::uart::Uart<'d, esp_hal::Async>, tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self`
- `split(&mut self) -> (EmbassySerialLinkTx<'_, Tx>, EmbassySerialLinkRx<'_, Rx>)` — Splits into independent full-duplex TX and RX halves.
- `is_streamed(&self) -> bool` — Always `false`.
- `mtu(&self) -> u16` — Maximum Zenoh payload size that fits in the framing buffers.

---

### `EmbassyHybridLinkManager<'net, Tx, Rx, const MTU: usize, const SOCKS: usize, const SERIAL_BUF: usize, const SERIAL_PORTS: usize = 1>`

Available when both `net` and `serial` features are enabled. Combines `EmbassyLinkManager` (`tcp/*`, `udp/*`) and `EmbassySerialLinkManager` (`serial/*`) under a single `ZLinkManager` (useful for gateways or `Broker` nodes bridging UART and Wi-Fi):

- `pub fn new(stack: Stack<'net>, serial: EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS>) -> Self`
- `#[cfg(feature = "esp-hal")] pub fn from_esp_uart(stack: Stack<'net>, uart: esp_hal::uart::Uart<'d, esp_hal::Async>) -> Self`
- `pub fn net(&self) -> &EmbassyLinkManager<'net, MTU, SOCKS>`
- `pub fn serial(&self) -> &EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS>`
- `pub fn serial_mut(&mut self) -> &mut EmbassySerialLinkManager<Tx, Rx, SERIAL_BUF, SERIAL_PORTS>`

Returns `EmbassyHybridLink<'a, Tx, Rx>` (`Tcp`, `Udp`, `Serial`).

---

## Usage Example (`esp-hal` + `embassy` on ESP32-S3)

```rust
use esp_hal::{
    clock::CpuClock,
    timer::timg::TimerGroup,
    uart::{Config as UartConfig, Uart},
};
use zenoh_embassy::{EmbassySerialLinkManager, serial_buffer_size};
use zenoh_nostd::session::*;

const BUFF_SIZE: usize = 512;
const SERIAL_BUF_SIZE: usize = serial_buffer_size(BUFF_SIZE);

type SerialLinkManager = EmbassySerialLinkManager<
    esp_hal::uart::UartTx<'static, esp_hal::Async>,
    esp_hal::uart::UartRx<'static, esp_hal::Async>,
    SERIAL_BUF_SIZE,
    1,
>;

struct AppConfig {
    transports: TransportLinkManager<SerialLinkManager>,
}

impl ZSessionConfig for AppConfig {
    type Buff = [u8; BUFF_SIZE];
    type LinkManager = SerialLinkManager;
    type SubCallbacks<'res> = FixedCapacitySubCallbacks<
        'res,
        8,
        zenoh::storage::RawOrBox<56>,
        zenoh::storage::RawOrBox<600>,
    >;
    type GetCallbacks<'res> = FixedCapacityGetCallbacks<
        'res,
        8,
        zenoh::storage::RawOrBox<1>,
        zenoh::storage::RawOrBox<32>,
    >;
    type QueryableCallbacks<'res> = FixedCapacityQueryableCallbacks<
        'res,
        Self,
        8,
        zenoh::storage::RawOrBox<32>,
        zenoh::storage::RawOrBox<952>,
    >;

    fn transports(&self) -> &TransportLinkManager<Self::LinkManager> {
        &self.transports
    }

    fn buff(&self) -> Self::Buff {
        [0u8; BUFF_SIZE]
    }
}

async fn run_serial_session(spawner: embassy_executor::Spawner) -> zenoh::ZResult<()> {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let mut uart = Uart::new(
        peripherals.UART1,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("Failed to initialize UART1")
    .with_tx(peripherals.GPIO17)
    .with_rx(peripherals.GPIO18)
    .into_async();
    let _ = uart.check_for_rx_errors();

    let config = AppConfig {
        transports: TransportLinkManager::from(SerialLinkManager::from_esp_uart(uart)),
    };

    let endpoint = Endpoint::try_from("serial/uart1")?;
    let session = zenoh::session!(static AppConfig: config)
        .connect(endpoint)
        .await?;

    // Spawn `session.run()` and publish/subscribe as usual...
    let _ = (spawner, session);
    Ok(())
}
```

### Multi-Port UART Broker / Gateway

Because `esp_hal::uart::UartTx<'d, Async>` and `UartRx<'d, Async>` erase the hardware peripheral via `AnyUart`, multiple ESP32 UART peripherals share the same type and can be registered in one `EmbassySerialLinkManager`:

```rust
let manager = EmbassySerialLinkManager::<_, _, SERIAL_BUF_SIZE, 2>::empty()
    .with_esp_uart("uart1", uart1)?
    .with_esp_uart("uart2", uart2)?;
```

Or bridge `serial/uart1` to Wi-Fi TCP using `EmbassyHybridLinkManager::from_esp_uart(stack, uart1)`.

---

## Testing

```bash
just check
cargo test --offline
```
