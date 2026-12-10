#![no_std]
#![no_main]

use embassy_futures::select::select;
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, channel::Channel};
use embassy_time::{Duration, Timer};
use esp_hal::{
    Async,
    clock::CpuClock,
    rng::Rng,
    timer::timg::TimerGroup,
    uart::{Config as UartConfig, Uart, UartRx, UartTx},
};
use esp_println as _;
use getrandom::{Error as RandError, register_custom_getrandom};
use static_cell::StaticCell;
use zenoh_embassy::{EmbassySerialLinkManager, serial_buffer_size};
use zenoh_nostd::session::*;

const BUFF_SIZE: usize = 512;
const SERIAL_BUF_SIZE: usize = serial_buffer_size(BUFF_SIZE);

const ENDPOINT: &str = match option_env!("ENDPOINT") {
    Some(v) => v,
    None => "serial/uart1",
};

const UART_BAUD: u32 = match u32::from_str_radix(
    match option_env!("UART_BAUD") {
        Some(v) => v,
        None => "115200",
    },
    10,
) {
    Ok(v) => v,
    Err(_) => 115_200,
};

const LISTEN: bool = matches!(
    usize::from_str_radix(
        match option_env!("LISTEN") {
            Some(v) => v,
            None => "0",
        },
        10,
    ),
    Ok(1)
);

type SerialLinkManager =
    EmbassySerialLinkManager<UartTx<'static, Async>, UartRx<'static, Async>, SERIAL_BUF_SIZE, 1>;

struct Esp32Config {
    transports: TransportLinkManager<SerialLinkManager>,
}

impl ZSessionConfig for Esp32Config {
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

#[embassy_executor::task]
async fn session_task(session: &'static Session<'static, Esp32Config>) {
    if let Err(e) = session.run().await {
        zenoh::error!("Error in session task: {}", e);
    }
}

async fn entry(spawner: embassy_executor::Spawner) -> zenoh::ZResult<()> {
    zenoh::info!("zenoh-nostd classic ESP32 UART example");

    let endpoint = Endpoint::try_from(ENDPOINT)?;

    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // UART1 routed to GPIO18 (TX) and GPIO19 (RX) so UART0 stays free for console/flashing.
    let mut uart = Uart::new(
        peripherals.UART1,
        UartConfig::default().with_baudrate(UART_BAUD),
    )
    .expect("Failed to initialize UART1")
    .with_tx(peripherals.GPIO18)
    .with_rx(peripherals.GPIO19)
    .into_async();
    let _ = uart.check_for_rx_errors();

    zenoh::info!(
        "Embassy initialized on ESP32 (UART1 TX=GPIO18 RX=GPIO19 @ {} baud)",
        UART_BAUD
    );

    let config = Esp32Config {
        transports: TransportLinkManager::from(SerialLinkManager::from_esp_uart(uart)),
    };

    let builder = zenoh::session!(static Esp32Config: config);

    if LISTEN {
        static CHANNEL: StaticCell<Channel<NoopRawMutex, FixedCapacitySample<128, 128>, 8>> =
            StaticCell::new();
        let channel: &'static _ = CHANNEL.init(Channel::new());

        let session = builder.listen(endpoint).await?;
        let subscriber = session
            .declare_subscriber(zenoh::keyexpr::new("demo/example/**")?)
            .channel(channel.dyn_sender(), channel.dyn_receiver())
            .finish()
            .await?;

        select(session.run(), async {
            while let Some(sample) = subscriber.recv().await {
                if let Ok(text) = core::str::from_utf8(sample.payload()) {
                    zenoh::info!(
                        "[Subscriber] Received ('{}': '{}')",
                        sample.keyexpr().as_str(),
                        text
                    );
                } else {
                    zenoh::info!(
                        "[Subscriber] Received ('{}': {} bytes)",
                        sample.keyexpr().as_str(),
                        sample.payload().len()
                    );
                }
            }
        })
        .await;
    } else {
        let session = builder.connect(endpoint).await?;
        spawner.must_spawn(session_task(session));

        let publisher = session
            .declare_publisher(zenoh::keyexpr::new("demo/example")?)
            .finish()
            .await?;

        let payload = b"Hello from classic ESP32!";
        loop {
            if publisher.put(payload).finish().await.is_ok() {
                zenoh::info!(
                    "[Publisher] Sent PUT ('{}': 'Hello from classic ESP32!')",
                    publisher.keyexpr().as_str()
                );
            }
            Timer::after(Duration::from_secs(1)).await;
        }
    }

    Ok(())
}

#[esp_rtos::main]
async fn main(spawner: embassy_executor::Spawner) {
    if let Err(e) = entry(spawner).await {
        zenoh::error!("Error in main: {}", e);
    }

    zenoh::info!("Exiting main");
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    zenoh::error!("Panic: {}", info);
    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();

register_custom_getrandom!(getrandom_custom);
pub fn getrandom_custom(bytes: &mut [u8]) -> Result<(), RandError> {
    Rng::new().read(bytes);
    Ok(())
}
