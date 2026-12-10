#![cfg_attr(any(feature = "esp32", feature = "esp32s3"), no_std)]
#![cfg_attr(any(feature = "esp32", feature = "esp32s3"), no_main)]
#![cfg_attr(feature = "wasm", no_main)]

use core::fmt::Write;

use serde::Serialize;
use zenoh_examples::*;
use zenoh_nostd::{cdr, ros2, session::*};

const DOMAIN_ID: u32 = 0;
const NODE_ID: u32 = 0;
const PUBLISHER_ID: u32 = 1;
const NODE_NAME: &str = "zenoh_nostd_talker";
const TOPIC_NAME: &str = "/chatter";
const ROS_TYPE: &str = "std_msgs/msg/String";
// RIHS01 type hash for std_msgs/msg/String (ROS 2 Humble / Jazzy / Kilted)
const TYPE_HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

/// Wire-compatible `std_msgs/msg/String` serialized to XCDR1 via `serde` + `zenoh_nostd::cdr`.
#[derive(Serialize)]
struct RosString<'a> {
    data: &'a str,
}

#[embassy_executor::task]
async fn session_task(session: &'static Session<'static, ExampleConfig>) {
    if let Err(e) = session.run().await {
        zenoh::error!("Error in session task: {}", e);
    }
}

async fn entry(spawner: embassy_executor::Spawner) -> zenoh::ZResult<()> {
    #[cfg(feature = "log")]
    env_logger::init();

    zenoh::info!("zenoh-nostd rmw_zenoh_cpp ROS 2 publisher example");

    let endpoint = Endpoint::try_from(ENDPOINT)?;
    let config = init_session_example(&spawner).await;
    let builder = zenoh::session!(static ExampleConfig: config);
    let session = if LISTEN {
        builder.listen(endpoint).await?
    } else {
        builder.connect(endpoint).await?
    };

    spawner.spawn(session_task(session)).unwrap();

    let topic = ros2::Ros2Topic::new(DOMAIN_ID, TOPIC_NAME, ROS_TYPE, TYPE_HASH);
    let zid = session.zid();

    // 1. Declare node & publisher @ros2_lv liveliness tokens for ROS 2 graph discovery.
    let node_lv_str = ros2::node_liveliness_keyexpr::<160>(
        DOMAIN_ID,
        zid,
        NODE_ID,
        ros2::DEFAULT_ENCLAVE,
        ros2::DEFAULT_NAMESPACE,
        NODE_NAME,
    )?;
    let _node_token = session
        .liveliness()
        .declare_token(zenoh::keyexpr::new(node_lv_str.as_str())?)
        .finish()
        .await?;

    let pub_lv_str = ros2::entity_liveliness_keyexpr::<320>(
        &topic,
        zid,
        NODE_ID,
        PUBLISHER_ID,
        ros2::EntityKind::Publisher,
        ros2::DEFAULT_ENCLAVE,
        ros2::DEFAULT_NAMESPACE,
        NODE_NAME,
    )?;
    let _pub_token = session
        .liveliness()
        .declare_token(zenoh::keyexpr::new(pub_lv_str.as_str())?)
        .finish()
        .await?;

    // 2. Declare the topic publisher on `<domain>/<topic>/<dds_type>/<type_hash>`.
    let topic_ke_str = ros2::topic_keyexpr::<256>(&topic)?;
    let publisher = session
        .declare_publisher(zenoh::keyexpr::new(topic_ke_str.as_str())?)
        .finish()
        .await?;

    zenoh::info!("ROS 2 talker ready on topic keyexpr '{}'", topic_ke_str.as_str());

    let mut seq: i64 = 0;
    let mut text = StackStr::<64>::new();
    let mut cdr_buf = [0u8; 128];

    loop {
        text.clear();
        let _ = write!(text, "Hello from zenoh-nostd #{seq}");

        let msg = RosString {
            data: text.as_str(),
        };
        if let Ok(len) = cdr::to_slice(&msg, &mut cdr_buf) {
            let ts_ns = (embassy_time::Instant::now().as_micros() as i64).saturating_mul(1000);
            let attachment = ros2::Ros2Attachment::from_zid(seq, ts_ns, zid).to_bytes();

            if publisher
                .put(&cdr_buf[..len])
                .attachment(&attachment)
                .finish()
                .await
                .is_ok()
            {
                zenoh::info!("[ROS2 Pub] seq={}: '{}'", seq, text.as_str());
            }
        }

        seq += 1;
        embassy_time::Timer::after(embassy_time::Duration::from_secs(1)).await;
    }
}

#[cfg_attr(feature = "std", embassy_executor::main)]
#[cfg_attr(feature = "wasm", embassy_executor::main)]
#[cfg_attr(any(feature = "esp32", feature = "esp32s3"), esp_rtos::main)]
async fn main(spawner: embassy_executor::Spawner) {
    if let Err(e) = entry(spawner).await {
        zenoh::error!("Error in main: {}", e);
    }

    zenoh::info!("Exiting main");
}

struct StackStr<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackStr<N> {
    const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    fn clear(&mut self) {
        self.len = 0;
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> Write for StackStr<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let end = self.len.checked_add(bytes.len()).ok_or(core::fmt::Error)?;
        if end > N {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
        Ok(())
    }
}

#[cfg(any(feature = "esp32", feature = "esp32s3"))]
mod esp_app_support {
    use esp_hal::rng::Rng;
    pub use esp_println as _;
    use getrandom::{Error, register_custom_getrandom};

    #[panic_handler]
    fn panic(info: &core::panic::PanicInfo) -> ! {
        zenoh_nostd::session::zenoh::error!("Panic: {}", info);

        loop {}
    }

    esp_bootloader_esp_idf::esp_app_desc!();

    register_custom_getrandom!(getrandom_custom);
    pub fn getrandom_custom(bytes: &mut [u8]) -> Result<(), Error> {
        Rng::new().read(bytes);
        Ok(())
    }
}
