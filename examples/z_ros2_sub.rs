#![cfg_attr(any(feature = "esp32", feature = "esp32s3"), no_std)]
#![cfg_attr(any(feature = "esp32", feature = "esp32s3"), no_main)]
#![cfg_attr(feature = "wasm", no_main)]

use serde::Deserialize;
use static_cell::StaticCell;
use zenoh_examples::*;
use zenoh_nostd::{cdr, ros2, session::*};

const DOMAIN_ID: u32 = 0;
const NODE_ID: u32 = 0;
const SUBSCRIBER_ID: u32 = 1;
const NODE_NAME: &str = "zenoh_nostd_listener";
const TOPIC_NAME: &str = "/chatter";
const ROS_TYPE: &str = "std_msgs/msg/String";
// RIHS01 type hash for std_msgs/msg/String (ROS 2 Humble / Jazzy / Kilted)
const TYPE_HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

/// Wire-compatible `std_msgs/msg/String` deserialized from XCDR1 via `serde` + `zenoh_nostd::cdr`.
#[derive(Deserialize)]
struct RosString<'a> {
    data: &'a str,
}

async fn entry(spawner: embassy_executor::Spawner) -> zenoh::ZResult<()> {
    #[cfg(feature = "log")]
    env_logger::init();

    zenoh::info!("zenoh-nostd rmw_zenoh_cpp ROS 2 subscriber example");

    static CHANNEL: StaticCell<
        embassy_sync::channel::Channel<
            embassy_sync::blocking_mutex::raw::NoopRawMutex,
            FixedCapacitySample<256, 256>,
            8,
        >,
    > = StaticCell::new();
    let channel: &'static _ = CHANNEL.init(embassy_sync::channel::Channel::new());

    static TOPIC_KE: StaticCell<ros2::Ros2Keyexpr<256>> = StaticCell::new();

    let endpoint = Endpoint::try_from(ENDPOINT)?;
    let config = init_session_example(&spawner).await;
    let builder = zenoh::session!(static ExampleConfig: config);
    let session = if LISTEN {
        builder.listen(endpoint).await?
    } else {
        builder.connect(endpoint).await?
    };

    let topic = ros2::Ros2Topic::new(DOMAIN_ID, TOPIC_NAME, ROS_TYPE, TYPE_HASH);
    let zid = session.zid();

    // 1. Declare node & subscriber @ros2_lv liveliness tokens for ROS 2 graph discovery.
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

    let sub_lv_str = ros2::entity_liveliness_keyexpr::<320>(
        &topic,
        zid,
        NODE_ID,
        SUBSCRIBER_ID,
        ros2::EntityKind::Subscriber,
        ros2::DEFAULT_ENCLAVE,
        ros2::DEFAULT_NAMESPACE,
        NODE_NAME,
    )?;
    let _sub_token = session
        .liveliness()
        .declare_token(zenoh::keyexpr::new(sub_lv_str.as_str())?)
        .finish()
        .await?;

    // 2. Declare the subscriber on `<domain>/<topic>/<dds_type>/<type_hash>`.
    let topic_ke = TOPIC_KE.init(ros2::topic_keyexpr::<256>(&topic)?);
    let subscriber = session
        .declare_subscriber(zenoh::keyexpr::new(topic_ke.as_str())?)
        .channel(channel.dyn_sender(), channel.dyn_receiver())
        .finish()
        .await?;

    zenoh::info!(
        "ROS 2 listener ready on topic keyexpr '{}'",
        topic_ke.as_str()
    );

    embassy_futures::select::select(session.run(), async {
        while let Some(sample) = subscriber.recv().await {
            match cdr::from_bytes::<RosString<'_>>(sample.payload()) {
                Ok(msg) => {
                    zenoh::info!("[ROS2 Sub] '{}': '{}'", TOPIC_NAME, msg.data);
                }
                Err(err) => {
                    zenoh::warn!(
                        "[ROS2 Sub] Failed to decode CDR payload ({} bytes): {}",
                        sample.payload().len(),
                        err
                    );
                }
            }
        }
    })
    .await;

    Ok(())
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
