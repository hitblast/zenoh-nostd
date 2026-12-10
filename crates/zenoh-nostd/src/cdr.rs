//! `#![no_std]` OMG XCDR1 (Common Data Representation) `serde` codec.
//!
//! Uses little-endian XCDR1 (`[0x00, 0x01, 0x00, 0x00]`) when serializing, matching
//! `rmw_zenoh_cpp` and ROS 2 DDS payloads, and supports both little-endian and
//! big-endian XCDR1 encapsulation headers when deserializing.

use core::fmt;

use serde::{
    Deserialize, Serialize,
    de::{self, DeserializeSeed, Visitor},
    ser,
};

#[cfg(feature = "defmt")]
use zenoh_proto::logging::defmt;

/// Encapsulation header for little-endian XCDR1 (`CDR_LE`).
pub const HEADER_LE: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

/// Encapsulation header for big-endian XCDR1 (`CDR_BE`).
pub const HEADER_BE: [u8; 4] = [0x00, 0x00, 0x00, 0x00];

const HEADER_LEN: usize = 4;

/// Result alias for CDR encoding/decoding operations.
pub type Result<T> = core::result::Result<T, CdrError>;

/// Errors produced during CDR serialization or deserialization.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CdrError {
    /// Destination slice cannot fit the encoded CDR payload.
    BufferTooSmall,
    /// Input ended unexpectedly while decoding a field.
    UnexpectedEof,
    /// Encapsulation header representation identifier is neither `CDR_LE` nor `CDR_BE`.
    InvalidHeader([u8; 2]),
    /// Boolean byte was neither `0` nor `1`.
    InvalidBool(u8),
    /// String payload is not valid UTF-8.
    InvalidUtf8,
    /// String payload lacked a trailing NUL byte.
    MissingNul,
    /// Sequence or string length exceeded `u32::MAX`.
    LengthOverflow,
    /// Sequence did not advertise a known length to `serde`.
    UnknownLength,
    /// `serde` construct has no direct XCDR1 mapping here.
    Unsupported(&'static str),
    /// Custom `serde` error (message dropped when `alloc` is disabled).
    Custom,
    /// Custom `serde` error with message.
    #[cfg(feature = "alloc")]
    Message(alloc::string::String),
}

impl fmt::Display for CdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BufferTooSmall => f.write_str("CDR output buffer too small"),
            Self::UnexpectedEof => f.write_str("unexpected end of CDR input"),
            Self::InvalidHeader(id) => write!(f, "unsupported CDR representation {:02x?}", id),
            Self::InvalidBool(v) => write!(f, "invalid CDR bool byte: {v}"),
            Self::InvalidUtf8 => f.write_str("invalid UTF-8 in CDR string"),
            Self::MissingNul => f.write_str("CDR string missing NUL terminator"),
            Self::LengthOverflow => f.write_str("CDR length exceeds u32::MAX"),
            Self::UnknownLength => f.write_str("CDR sequence requires known length"),
            Self::Unsupported(kind) => write!(f, "unsupported CDR type: {kind}"),
            Self::Custom => f.write_str("CDR serde error"),
            #[cfg(feature = "alloc")]
            Self::Message(msg) => f.write_str(msg),
        }
    }
}

impl core::error::Error for CdrError {}

#[cfg(feature = "defmt")]
impl defmt::Format for CdrError {
    fn format(&self, fmt: defmt::Formatter) {
        match self {
            Self::BufferTooSmall => defmt::write!(fmt, "CDR output buffer too small"),
            Self::UnexpectedEof => defmt::write!(fmt, "unexpected end of CDR input"),
            Self::InvalidHeader(id) => {
                defmt::write!(fmt, "unsupported CDR representation {:?}", id)
            }
            Self::InvalidBool(v) => defmt::write!(fmt, "invalid CDR bool byte: {}", v),
            Self::InvalidUtf8 => defmt::write!(fmt, "invalid UTF-8 in CDR string"),
            Self::MissingNul => defmt::write!(fmt, "CDR string missing NUL terminator"),
            Self::LengthOverflow => defmt::write!(fmt, "CDR length exceeds u32::MAX"),
            Self::UnknownLength => defmt::write!(fmt, "CDR sequence requires known length"),
            Self::Unsupported(kind) => defmt::write!(fmt, "unsupported CDR type: {}", kind),
            Self::Custom => defmt::write!(fmt, "CDR serde error"),
            #[cfg(feature = "alloc")]
            Self::Message(msg) => defmt::write!(fmt, "{}", msg.as_str()),
        }
    }
}

impl ser::Error for CdrError {
    fn custom<T: fmt::Display>(_msg: T) -> Self {
        #[cfg(feature = "alloc")]
        {
            use alloc::string::ToString;
            Self::Message(_msg.to_string())
        }
        #[cfg(not(feature = "alloc"))]
        {
            Self::Custom
        }
    }
}

impl de::Error for CdrError {
    fn custom<T: fmt::Display>(_msg: T) -> Self {
        #[cfg(feature = "alloc")]
        {
            use alloc::string::ToString;
            Self::Message(_msg.to_string())
        }
        #[cfg(not(feature = "alloc"))]
        {
            Self::Custom
        }
    }
}

/// Serializes `value` as little-endian XCDR1 (including the 4-byte encapsulation header)
/// into `out`, returning the number of bytes written.
pub fn to_slice<T>(value: &T, out: &mut [u8]) -> Result<usize>
where
    T: Serialize + ?Sized,
{
    let (header, body) = out
        .split_at_mut_checked(HEADER_LEN)
        .ok_or(CdrError::BufferTooSmall)?;
    header.copy_from_slice(&HEADER_LE);
    let mut serializer = Serializer::new(SliceWriter::new(body));
    value.serialize(&mut serializer)?;
    Ok(HEADER_LEN + serializer.position())
}

/// Serializes `value` as little-endian XCDR1 (including the 4-byte encapsulation header)
/// into a newly allocated `Vec<u8>`.
#[cfg(feature = "alloc")]
pub fn to_vec<T>(value: &T) -> Result<alloc::vec::Vec<u8>>
where
    T: Serialize + ?Sized,
{
    let mut out = alloc::vec::Vec::from(HEADER_LE);
    value.serialize(&mut Serializer::new(&mut out))?;
    Ok(out)
}

/// Deserializes `T` from an encapsulated XCDR1 byte slice (`CDR_LE` or `CDR_BE`).
pub fn from_bytes<'de, T>(bytes: &'de [u8]) -> Result<T>
where
    T: Deserialize<'de>,
{
    let (header, body) = bytes
        .split_at_checked(HEADER_LEN)
        .ok_or(CdrError::UnexpectedEof)?;
    let big_endian = match [header[0], header[1]] {
        [0x00, 0x01] => false,
        [0x00, 0x00] => true,
        other => return Err(CdrError::InvalidHeader(other)),
    };
    T::deserialize(&mut Deserializer::new(body, big_endian))
}

trait Write {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()>;
}

struct SliceWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl<'a> SliceWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, len: 0 }
    }
}

impl Write for SliceWriter<'_> {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        let end = self.len.checked_add(bytes.len()).ok_or(CdrError::BufferTooSmall)?;
        self.buf
            .get_mut(self.len..end)
            .ok_or(CdrError::BufferTooSmall)?
            .copy_from_slice(bytes);
        self.len = end;
        Ok(())
    }
}

#[cfg(feature = "alloc")]
impl Write for &mut alloc::vec::Vec<u8> {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        self.extend_from_slice(bytes);
        Ok(())
    }
}

struct Serializer<W> {
    out: W,
    pos: usize,
}

impl<W: Write> Serializer<W> {
    fn new(out: W) -> Self {
        Self { out, pos: 0 }
    }

    fn position(&self) -> usize {
        self.pos
    }

    fn write(&mut self, bytes: &[u8]) -> Result<()> {
        self.out.write_all(bytes)?;
        self.pos += bytes.len();
        Ok(())
    }

    fn align(&mut self, alignment: usize) -> Result<()> {
        let padding = (alignment - (self.pos % alignment)) % alignment;
        self.write(&[0u8; 8][..padding])
    }

    fn primitive<const N: usize>(&mut self, bytes: [u8; N]) -> Result<()> {
        self.align(N)?;
        self.write(&bytes)
    }

    fn length(&mut self, len: usize) -> Result<()> {
        let len = u32::try_from(len).map_err(|_| CdrError::LengthOverflow)?;
        self.primitive(len.to_le_bytes())
    }
}

impl<W: Write> ser::Serializer for &mut Serializer<W> {
    type Ok = ();
    type Error = CdrError;
    type SerializeSeq = Self;
    type SerializeTuple = Self;
    type SerializeTupleStruct = Self;
    type SerializeTupleVariant = ser::Impossible<(), CdrError>;
    type SerializeMap = ser::Impossible<(), CdrError>;
    type SerializeStruct = Self;
    type SerializeStructVariant = ser::Impossible<(), CdrError>;

    fn serialize_bool(self, v: bool) -> Result<()> {
        self.write(&[u8::from(v)])
    }

    fn serialize_i8(self, v: i8) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_i16(self, v: i16) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_i32(self, v: i32) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_i64(self, v: i64) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_u8(self, v: u8) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_u16(self, v: u16) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_u32(self, v: u32) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_u64(self, v: u64) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_f32(self, v: f32) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_f64(self, v: f64) -> Result<()> {
        self.primitive(v.to_le_bytes())
    }

    fn serialize_char(self, _v: char) -> Result<()> {
        Err(CdrError::Unsupported("char"))
    }

    fn serialize_str(self, v: &str) -> Result<()> {
        let with_nul = v.len().checked_add(1).ok_or(CdrError::LengthOverflow)?;
        self.length(with_nul)?;
        self.write(v.as_bytes())?;
        self.write(&[0])
    }

    fn serialize_bytes(self, v: &[u8]) -> Result<()> {
        self.length(v.len())?;
        self.write(v)
    }

    fn serialize_none(self) -> Result<()> {
        Err(CdrError::Unsupported("Option"))
    }

    fn serialize_some<T: Serialize + ?Sized>(self, _value: &T) -> Result<()> {
        Err(CdrError::Unsupported("Option"))
    }

    fn serialize_unit(self) -> Result<()> {
        Ok(())
    }

    fn serialize_unit_struct(self, _name: &'static str) -> Result<()> {
        Ok(())
    }

    fn serialize_unit_variant(self, _: &'static str, _: u32, _: &'static str) -> Result<()> {
        Err(CdrError::Unsupported("enum"))
    }

    fn serialize_newtype_struct<T: Serialize + ?Sized>(
        self,
        _name: &'static str,
        value: &T,
    ) -> Result<()> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: Serialize + ?Sized>(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: &T,
    ) -> Result<()> {
        Err(CdrError::Unsupported("enum"))
    }

    fn serialize_seq(self, len: Option<usize>) -> Result<Self> {
        self.length(len.ok_or(CdrError::UnknownLength)?)?;
        Ok(self)
    }

    fn serialize_tuple(self, _len: usize) -> Result<Self> {
        Ok(self)
    }

    fn serialize_tuple_struct(self, _name: &'static str, _len: usize) -> Result<Self> {
        Ok(self)
    }

    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Self::SerializeTupleVariant> {
        Err(CdrError::Unsupported("enum"))
    }

    fn serialize_map(self, _len: Option<usize>) -> Result<Self::SerializeMap> {
        Err(CdrError::Unsupported("map"))
    }

    fn serialize_struct(self, _name: &'static str, _len: usize) -> Result<Self> {
        Ok(self)
    }

    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Self::SerializeStructVariant> {
        Err(CdrError::Unsupported("enum"))
    }

    fn collect_str<T: fmt::Display + ?Sized>(self, _value: &T) -> Result<()> {
        Err(CdrError::Unsupported("Display value"))
    }

    fn is_human_readable(&self) -> bool {
        false
    }
}

impl<W: Write> ser::SerializeSeq for &mut Serializer<W> {
    type Ok = ();
    type Error = CdrError;

    fn serialize_element<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<()> {
        value.serialize(&mut **self)
    }

    fn end(self) -> Result<()> {
        Ok(())
    }
}

impl<W: Write> ser::SerializeTuple for &mut Serializer<W> {
    type Ok = ();
    type Error = CdrError;

    fn serialize_element<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<()> {
        value.serialize(&mut **self)
    }

    fn end(self) -> Result<()> {
        Ok(())
    }
}

impl<W: Write> ser::SerializeTupleStruct for &mut Serializer<W> {
    type Ok = ();
    type Error = CdrError;

    fn serialize_field<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<()> {
        value.serialize(&mut **self)
    }

    fn end(self) -> Result<()> {
        Ok(())
    }
}

impl<W: Write> ser::SerializeStruct for &mut Serializer<W> {
    type Ok = ();
    type Error = CdrError;

    fn serialize_field<T: Serialize + ?Sized>(
        &mut self,
        _key: &'static str,
        value: &T,
    ) -> Result<()> {
        value.serialize(&mut **self)
    }

    fn end(self) -> Result<()> {
        Ok(())
    }
}

struct Deserializer<'de> {
    input: &'de [u8],
    pos: usize,
    big_endian: bool,
}

macro_rules! read_primitive {
    ($name:ident, $ty:ty) => {
        fn $name(&mut self) -> Result<$ty> {
            let bytes = self.primitive::<{ core::mem::size_of::<$ty>() }>()?;
            Ok(if self.big_endian {
                <$ty>::from_be_bytes(bytes)
            } else {
                <$ty>::from_le_bytes(bytes)
            })
        }
    };
}

impl<'de> Deserializer<'de> {
    fn new(input: &'de [u8], big_endian: bool) -> Self {
        Self {
            input,
            pos: 0,
            big_endian,
        }
    }

    fn remaining(&self) -> usize {
        self.input.len() - self.pos
    }

    fn take(&mut self, len: usize) -> Result<&'de [u8]> {
        let end = self.pos.checked_add(len).ok_or(CdrError::UnexpectedEof)?;
        let bytes = self
            .input
            .get(self.pos..end)
            .ok_or(CdrError::UnexpectedEof)?;
        self.pos = end;
        Ok(bytes)
    }

    fn align(&mut self, alignment: usize) -> Result<()> {
        let padding = (alignment - (self.pos % alignment)) % alignment;
        self.take(padding).map(drop)
    }

    fn primitive<const N: usize>(&mut self) -> Result<[u8; N]> {
        self.align(N)?;
        let mut bytes = [0u8; N];
        bytes.copy_from_slice(self.take(N)?);
        Ok(bytes)
    }

    read_primitive!(read_u16, u16);
    read_primitive!(read_u32, u32);
    read_primitive!(read_u64, u64);
    read_primitive!(read_i16, i16);
    read_primitive!(read_i32, i32);
    read_primitive!(read_i64, i64);
    read_primitive!(read_f32, f32);
    read_primitive!(read_f64, f64);

    fn read_u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn read_length(&mut self) -> Result<usize> {
        let len = usize::try_from(self.read_u32()?).map_err(|_| CdrError::UnexpectedEof)?;
        if len > self.remaining() {
            return Err(CdrError::UnexpectedEof);
        }
        Ok(len)
    }

    fn read_str(&mut self) -> Result<&'de str> {
        let len = self.read_length()?;
        if len == 0 {
            return Ok("");
        }
        let (text, nul) = self.take(len)?.split_at(len - 1);
        if nul != [0] {
            return Err(CdrError::MissingNul);
        }
        core::str::from_utf8(text).map_err(|_| CdrError::InvalidUtf8)
    }
}

struct Elements<'a, 'de> {
    de: &'a mut Deserializer<'de>,
    left: usize,
}

impl<'de> de::SeqAccess<'de> for Elements<'_, 'de> {
    type Error = CdrError;

    fn next_element_seed<T: DeserializeSeed<'de>>(&mut self, seed: T) -> Result<Option<T::Value>> {
        if self.left == 0 {
            return Ok(None);
        }
        self.left -= 1;
        seed.deserialize(&mut *self.de).map(Some)
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.left)
    }
}

impl<'de> de::Deserializer<'de> for &mut Deserializer<'de> {
    type Error = CdrError;

    fn deserialize_any<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("self-describing deserialize"))
    }

    fn deserialize_bool<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        match self.read_u8()? {
            0 => visitor.visit_bool(false),
            1 => visitor.visit_bool(true),
            other => Err(CdrError::InvalidBool(other)),
        }
    }

    fn deserialize_i8<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_i8(i8::from_le_bytes([self.read_u8()?]))
    }

    fn deserialize_i16<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_i16(self.read_i16()?)
    }

    fn deserialize_i32<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_i32(self.read_i32()?)
    }

    fn deserialize_i64<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_i64(self.read_i64()?)
    }

    fn deserialize_u8<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_u8(self.read_u8()?)
    }

    fn deserialize_u16<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_u16(self.read_u16()?)
    }

    fn deserialize_u32<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_u32(self.read_u32()?)
    }

    fn deserialize_u64<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_u64(self.read_u64()?)
    }

    fn deserialize_f32<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_f32(self.read_f32()?)
    }

    fn deserialize_f64<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_f64(self.read_f64()?)
    }

    fn deserialize_char<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("char"))
    }

    fn deserialize_str<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_borrowed_str(self.read_str()?)
    }

    fn deserialize_string<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        self.deserialize_str(visitor)
    }

    fn deserialize_bytes<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        let len = self.read_length()?;
        visitor.visit_borrowed_bytes(self.take(len)?)
    }

    fn deserialize_byte_buf<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        self.deserialize_bytes(visitor)
    }

    fn deserialize_option<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("Option"))
    }

    fn deserialize_unit<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        visitor.visit_unit()
    }

    fn deserialize_unit_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        visitor: V,
    ) -> Result<V::Value> {
        visitor.visit_unit()
    }

    fn deserialize_newtype_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        visitor: V,
    ) -> Result<V::Value> {
        visitor.visit_newtype_struct(self)
    }

    fn deserialize_seq<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value> {
        let len = self.read_length()?;
        visitor.visit_seq(Elements { de: self, left: len })
    }

    fn deserialize_tuple<V: Visitor<'de>>(self, len: usize, visitor: V) -> Result<V::Value> {
        visitor.visit_seq(Elements { de: self, left: len })
    }

    fn deserialize_tuple_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        len: usize,
        visitor: V,
    ) -> Result<V::Value> {
        self.deserialize_tuple(len, visitor)
    }

    fn deserialize_map<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("map"))
    }

    fn deserialize_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value> {
        self.deserialize_tuple(fields.len(), visitor)
    }

    fn deserialize_enum<V: Visitor<'de>>(
        self,
        _name: &'static str,
        _variants: &'static [&'static str],
        _visitor: V,
    ) -> Result<V::Value> {
        Err(CdrError::Unsupported("enum"))
    }

    fn deserialize_identifier<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("identifier"))
    }

    fn deserialize_ignored_any<V: Visitor<'de>>(self, _visitor: V) -> Result<V::Value> {
        Err(CdrError::Unsupported("self-describing deserialize"))
    }

    fn is_human_readable(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use serde::{Deserialize, Serialize};

    use super::*;

    #[derive(Debug, PartialEq, Serialize, Deserialize)]
    struct RosString<'a> {
        data: &'a str,
    }

    #[derive(Debug, PartialEq, Serialize, Deserialize)]
    struct AlignedSample {
        flag: bool,
        ts: u64,
        tag: u16,
        values: [f32; 3],
    }

    #[test]
    fn ros_string_matches_xcdr1_wire_format() {
        let msg = RosString { data: "hi" };
        let mut buf = [0u8; 32];
        let len = to_slice(&msg, &mut buf).unwrap();

        assert_eq!(
            &buf[..len],
            &[
                0x00, 0x01, 0x00, 0x00, // CDR_LE header
                0x03, 0x00, 0x00, 0x00, // length = 3 (including NUL)
                b'h', b'i', 0x00, // UTF-8 + NUL
            ]
        );

        let decoded: RosString<'_> = from_bytes(&buf[..len]).unwrap();
        assert_eq!(decoded, msg);
    }

    #[test]
    fn alignment_and_roundtrip() {
        let sample = AlignedSample {
            flag: true,
            ts: 0x0102_0304_0506_0708,
            tag: 0xABCD,
            values: [1.5, -2.25, 3.75],
        };

        let mut buf = [0u8; 64];
        let len = to_slice(&sample, &mut buf).unwrap();

        // After 4-byte header:
        // pos 0: bool (1 byte)
        // pos 1..8: 7 bytes alignment padding for u64
        // pos 8..16: u64 (8 bytes)
        // pos 16..18: u16 (2 bytes)
        // pos 18..20: 2 bytes alignment padding for f32
        // pos 20..32: [f32; 3] (12 bytes)
        assert_eq!(len, 4 + 32);
        assert_eq!(&buf[4 + 1..4 + 8], &[0u8; 7]);

        let decoded: AlignedSample = from_bytes(&buf[..len]).unwrap();
        assert_eq!(decoded, sample);
    }

    #[test]
    fn big_endian_decode_and_errors() {
        let be_payload = [
            0x00, 0x00, 0x00, 0x00, // CDR_BE
            0x00, 0x00, 0x00, 0x03, // length = 3 BE
            b'o', b'k', 0x00,
        ];
        let decoded: RosString<'_> = from_bytes(&be_payload).unwrap();
        assert_eq!(decoded.data, "ok");

        assert_eq!(
            to_slice(&decoded, &mut [0u8; 2]),
            Err(CdrError::BufferTooSmall)
        );
        assert_eq!(
            from_bytes::<RosString<'_>>(&[0x00, 0x02, 0x00, 0x00]),
            Err(CdrError::InvalidHeader([0x00, 0x02]))
        );
        assert_eq!(
            from_bytes::<bool>(&[0x00, 0x01, 0x00, 0x00, 0x02]),
            Err(CdrError::InvalidBool(2))
        );
    }
}
