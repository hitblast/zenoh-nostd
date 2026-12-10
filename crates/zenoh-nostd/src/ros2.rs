//! `rmw_zenoh_cpp` interoperability helpers (`#![no_std]`).
//!
//! Provides topic key expression construction, `@ros2_lv/...` liveliness token
//! formatting, and 33-byte little-endian attachment encoding matching `rmw_zenoh_cpp`.

use core::fmt::{self, Write};

use zenoh_proto::{CollectionError, Error, KeyexprError, fields::ZenohIdProto, keyexpr};

#[cfg(feature = "defmt")]
use zenoh_proto::logging::defmt;

/// Fixed-capacity UTF-8 buffer returned by ROS 2 key-expression builders.
pub type Ros2Keyexpr<const N: usize> = heapless::String<N>;

/// Length in bytes of an `rmw_zenoh_cpp` Zenoh message attachment.
pub const ATTACHMENT_LEN: usize = 33;

/// Default ROS 2 QoS key-expression segment matching `rmw_zenoh_cpp` defaults
/// (Reliable, Volatile, KeepLast(7), default deadline/lifespan/liveliness).
pub const DEFAULT_QOS: &str = "::,7:,:,:,,";

/// Default ROS 2 security enclave.
pub const DEFAULT_ENCLAVE: &str = "/";

/// Default ROS 2 node namespace.
pub const DEFAULT_NAMESPACE: &str = "/";

/// Entity kind tag used in `@ros2_lv` liveliness tokens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntityKind {
    /// ROS 2 Node (`NN`).
    Node,
    /// Message Publisher (`MP`).
    Publisher,
    /// Message Subscriber (`MS`).
    Subscriber,
}

impl EntityKind {
    /// Returns the `rmw_zenoh_cpp` entity kind code.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Node => "NN",
            Self::Publisher => "MP",
            Self::Subscriber => "MS",
        }
    }
}

/// Metadata describing a ROS 2 topic for `rmw_zenoh_cpp`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ros2Topic<'a> {
    /// ROS 2 domain ID (`ROS_DOMAIN_ID`, typically `0`).
    pub domain_id: u32,
    /// Fully qualified or relative topic name (e.g., `"/chatter"` or `"chatter"`).
    pub topic: &'a str,
    /// Either a ROS 2 interface name (`"std_msgs/msg/String"`) or DDS type name
    /// (`"std_msgs::msg::dds_::String_"`).
    pub ros_type: &'a str,
    /// ROS 2 type hash string (e.g., `"RIHS01_..."`).
    pub type_hash: &'a str,
    /// Encoded `rmw_zenoh_cpp` QoS segment (defaults to [`DEFAULT_QOS`]).
    pub qos: &'a str,
}

impl<'a> Ros2Topic<'a> {
    /// Creates a [`Ros2Topic`] with [`DEFAULT_QOS`].
    pub const fn new(
        domain_id: u32,
        topic: &'a str,
        ros_type: &'a str,
        type_hash: &'a str,
    ) -> Self {
        Self {
            domain_id,
            topic,
            ros_type,
            type_hash,
            qos: DEFAULT_QOS,
        }
    }

    /// Overrides the encoded QoS segment.
    pub const fn with_qos(mut self, qos: &'a str) -> Self {
        self.qos = qos;
        self
    }
}

/// 33-byte little-endian `rmw_zenoh_cpp` message attachment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ros2Attachment {
    /// Monotonic publication sequence number.
    pub sequence_number: i64,
    /// Publication timestamp in nanoseconds since the Unix epoch.
    pub source_timestamp_ns: i64,
    /// 16-byte ROS 2 publisher/client GID.
    pub gid: [u8; 16],
}

impl Ros2Attachment {
    /// Creates a new attachment from explicit metadata fields.
    pub const fn new(sequence_number: i64, source_timestamp_ns: i64, gid: [u8; 16]) -> Self {
        Self {
            sequence_number,
            source_timestamp_ns,
            gid,
        }
    }

    /// Creates an attachment using `zid`'s 16 little-endian bytes as the publisher GID.
    pub fn from_zid(sequence_number: i64, source_timestamp_ns: i64, zid: ZenohIdProto) -> Self {
        Self::new(sequence_number, source_timestamp_ns, zid.as_le_bytes())
    }

    /// Encodes the attachment into the 33-byte little-endian wire layout expected by `rmw_zenoh_cpp`.
    pub fn to_bytes(&self) -> [u8; ATTACHMENT_LEN] {
        let mut buf = [0u8; ATTACHMENT_LEN];
        buf[0..8].copy_from_slice(&self.sequence_number.to_le_bytes());
        buf[8..16].copy_from_slice(&self.source_timestamp_ns.to_le_bytes());
        buf[16] = 16;
        buf[17..33].copy_from_slice(&self.gid);
        buf
    }

    /// Decodes a 33-byte little-endian `rmw_zenoh_cpp` attachment.
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < ATTACHMENT_LEN || bytes[16] != 16 {
            return None;
        }
        let sequence_number = i64::from_le_bytes(bytes[0..8].try_into().ok()?);
        let source_timestamp_ns = i64::from_le_bytes(bytes[8..16].try_into().ok()?);
        let gid: [u8; 16] = bytes[17..33].try_into().ok()?;
        Some(Self {
            sequence_number,
            source_timestamp_ns,
            gid,
        })
    }
}

/// Errors produced when formatting ROS 2 / `rmw_zenoh_cpp` key expressions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ros2Error {
    /// Target fixed-capacity string buffer was too small.
    BufferTooSmall,
    /// ROS 2 type string is neither `pkg/ns/Type` nor `pkg::ns::dds_::Type_`.
    InvalidRosType,
    /// Resulting key expression failed Zenoh keyexpr validation.
    InvalidKeyexpr(KeyexprError),
}

impl core::fmt::Display for Ros2Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BufferTooSmall => f.write_str("ROS 2 keyexpr buffer too small"),
            Self::InvalidRosType => f.write_str("invalid ROS 2 type name"),
            Self::InvalidKeyexpr(e) => write!(f, "invalid ROS 2 keyexpr: {e}"),
        }
    }
}

impl core::error::Error for Ros2Error {}

#[cfg(feature = "defmt")]
impl defmt::Format for Ros2Error {
    fn format(&self, fmt: defmt::Formatter) {
        match self {
            Self::BufferTooSmall => defmt::write!(fmt, "ROS 2 keyexpr buffer too small"),
            Self::InvalidRosType => defmt::write!(fmt, "invalid ROS 2 type name"),
            Self::InvalidKeyexpr(e) => defmt::write!(fmt, "invalid ROS 2 keyexpr: {}", e),
        }
    }
}

impl From<fmt::Error> for Ros2Error {
    fn from(_: fmt::Error) -> Self {
        Self::BufferTooSmall
    }
}

impl From<KeyexprError> for Ros2Error {
    fn from(err: KeyexprError) -> Self {
        Self::InvalidKeyexpr(err)
    }
}

impl From<Ros2Error> for Error {
    fn from(err: Ros2Error) -> Self {
        match err {
            Ros2Error::BufferTooSmall => CollectionError::CollectionTooSmall.into(),
            Ros2Error::InvalidRosType => KeyexprError::EmptyChunk.into(),
            Ros2Error::InvalidKeyexpr(e) => e.into(),
        }
    }
}

/// Builds the `rmw_zenoh_cpp` topic key expression:
/// `<domain_id>/<topic>/<dds_type>/<type_hash>`.
pub fn topic_keyexpr<const N: usize>(
    topic: &Ros2Topic<'_>,
) -> core::result::Result<heapless::String<N>, Ros2Error> {
    let mut out = heapless::String::<N>::new();
    let clean_topic = topic.topic.trim_start_matches('/');
    if clean_topic.is_empty() {
        return Err(Ros2Error::InvalidKeyexpr(KeyexprError::EmptyChunk));
    }

    write!(out, "{}/{}/", topic.domain_id, clean_topic)?;
    write_dds_type(&mut out, topic.ros_type)?;
    write!(out, "/{}", topic.type_hash)?;

    keyexpr::new(out.as_str())?;
    Ok(out)
}

/// Builds a node liveliness token (`NN`):
/// `@ros2_lv/<domain_id>/<zid>/<node_id>/<node_id>/NN/<enclave>/<namespace>/<node_name>`.
pub fn node_liveliness_keyexpr<const N: usize>(
    domain_id: u32,
    zid: ZenohIdProto,
    node_id: u32,
    enclave: &str,
    namespace: &str,
    node_name: &str,
) -> core::result::Result<heapless::String<N>, Ros2Error> {
    let mut out = heapless::String::<N>::new();
    write!(out, "@ros2_lv/{domain_id}/{zid}/{node_id}/{node_id}/NN/")?;
    write_mangled(&mut out, enclave)?;
    out.write_char('/')?;
    write_mangled(&mut out, namespace)?;
    write!(out, "/{node_name}")?;

    keyexpr::new(out.as_str())?;
    Ok(out)
}

/// Builds an entity liveliness token (`MP` for publisher or `MS` for subscriber):
/// `@ros2_lv/<domain_id>/<zid>/<node_id>/<entity_id>/<kind>/<enclave>/<namespace>/<node_name>/<mangled_topic>/<dds_type>/<type_hash>/<qos>`.
#[allow(clippy::too_many_arguments)]
pub fn entity_liveliness_keyexpr<const N: usize>(
    topic: &Ros2Topic<'_>,
    zid: ZenohIdProto,
    node_id: u32,
    entity_id: u32,
    kind: EntityKind,
    enclave: &str,
    namespace: &str,
    node_name: &str,
) -> core::result::Result<heapless::String<N>, Ros2Error> {
    let mut out = heapless::String::<N>::new();
    write!(
        out,
        "@ros2_lv/{}/{zid}/{node_id}/{entity_id}/{}/",
        topic.domain_id,
        kind.as_str()
    )?;
    write_mangled(&mut out, enclave)?;
    out.write_char('/')?;
    write_mangled(&mut out, namespace)?;
    write!(out, "/{node_name}/")?;
    write_mangled(&mut out, topic.topic)?;
    out.write_char('/')?;
    write_dds_type(&mut out, topic.ros_type)?;
    write!(out, "/{}/{}", topic.type_hash, topic.qos)?;

    keyexpr::new(out.as_str())?;
    Ok(out)
}

fn write_dds_type(out: &mut impl Write, ros_type: &str) -> core::result::Result<(), Ros2Error> {
    if ros_type.contains("::") {
        out.write_str(ros_type)?;
        return Ok(());
    }

    let mut parts = ros_type.split('/');
    let Some(pkg) = parts.next() else {
        return Err(Ros2Error::InvalidRosType);
    };
    let Some(ns) = parts.next() else {
        return Err(Ros2Error::InvalidRosType);
    };
    let Some(ty) = parts.next() else {
        return Err(Ros2Error::InvalidRosType);
    };
    if parts.next().is_some() || pkg.is_empty() || ns.is_empty() || ty.is_empty() {
        return Err(Ros2Error::InvalidRosType);
    }

    write!(out, "{pkg}::{ns}::dds_::{ty}_")?;
    Ok(())
}

fn write_mangled(out: &mut impl Write, name: &str) -> fmt::Result {
    let trimmed = name.trim_matches('/');
    if trimmed.is_empty() {
        return out.write_char('%');
    }

    out.write_char('%')?;
    for ch in trimmed.chars() {
        if ch == '/' {
            out.write_char('%')?;
        } else {
            out.write_char(ch)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

    #[test]
    fn topic_keyexpr_formats_dds_type_and_domain() {
        let topic = Ros2Topic::new(0, "/chatter", "std_msgs/msg/String", HASH);
        let ke = topic_keyexpr::<256>(&topic).unwrap();
        assert_eq!(
            ke.as_str(),
            "0/chatter/std_msgs::msg::dds_::String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
        );
    }

    #[test]
    fn liveliness_keyexprs_match_rmw_zenoh_layout() {
        let zid = ZenohIdProto::try_from(&[0x01, 0x23, 0x45, 0x67][..]).unwrap();
        let node_ke = node_liveliness_keyexpr::<160>(
            0,
            zid,
            0,
            DEFAULT_ENCLAVE,
            "/robot1",
            "esp32_talker",
        )
        .unwrap();
        assert_eq!(
            node_ke.as_str(),
            "@ros2_lv/0/67452301/0/0/NN/%/%robot1/esp32_talker"
        );

        let topic = Ros2Topic::new(0, "/robot1/chatter", "std_msgs/msg/String", HASH);
        let pub_ke = entity_liveliness_keyexpr::<320>(
            &topic,
            zid,
            0,
            1,
            EntityKind::Publisher,
            DEFAULT_ENCLAVE,
            DEFAULT_NAMESPACE,
            "esp32_talker",
        )
        .unwrap();
        assert_eq!(
            pub_ke.as_str(),
            "@ros2_lv/0/67452301/0/1/MP/%/%/esp32_talker/%robot1%chatter/std_msgs::msg::dds_::String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,7:,:,:,,"
        );
    }

    #[test]
    fn attachment_encodes_33_bytes_le() {
        let gid = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];
        let att = Ros2Attachment::new(42, 1_700_000_000_000, gid);
        let bytes = att.to_bytes();
        assert_eq!(bytes.len(), 33);
        assert_eq!(bytes[16], 16);
        assert_eq!(Ros2Attachment::from_bytes(&bytes), Some(att));
    }
}
