use std::ops::Range;

use super::{PREFIX, RobotPose, SYNC, StreamId, Value, crc, decode::frame_len};

/// A validated record with its original, transport-independent frame.
#[derive(Clone, Debug)]
pub struct Packet {
    bytes: Vec<u8>,
    stream: StreamId,
    micros: Option<u64>,
    after_stream: usize,
    kind: Range<usize>,
}

impl Packet {
    pub fn from_frame(frame: &[u8]) -> Option<Self> {
        if !frame.starts_with(&SYNC) || frame_len(frame)? != frame.len() {
            return None;
        }
        Self::from_sized_frame(frame)
    }

    pub(super) fn from_sized_frame(frame: &[u8]) -> Option<Self> {
        let end = frame.len() - 2;
        let expected = u16::from_le_bytes(frame[end..].try_into().ok()?);
        if crc(&frame[SYNC.len()..end]) != expected {
            return None;
        }
        let mut input = Input(&frame[PREFIX..end]);
        let stream = input.integer()?;
        let after_stream = end - input.0.len();
        let micros = match input.byte()? {
            0 => None,
            1 => Some(input.integer()?),
            _ => return None,
        };
        let kind = input.label()?;
        let kind_end = end - input.0.len();
        let kind = kind_end - kind.len()..kind_end;
        while !input.0.is_empty() {
            input.field()?;
        }
        Some(Self {
            bytes: frame.to_vec(),
            stream,
            micros,
            after_stream,
            kind,
        })
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub(super) fn after_stream(&self) -> &[u8] {
        &self.bytes[self.after_stream..self.bytes.len() - 2]
    }

    pub fn stream_id(&self) -> StreamId {
        self.stream
    }

    pub fn micros(&self) -> Option<u64> {
        self.micros
    }

    pub fn kind(&self) -> &str {
        std::str::from_utf8(&self.bytes[self.kind.clone()]).unwrap_or_default()
    }

    pub fn robot_pose(&self) -> Option<RobotPose> {
        if self.kind() != "ROBOT_POSE" {
            return None;
        }
        RobotPose::from_fields(|name| self.value(name))
    }

    pub fn value(&self, name: &str) -> Option<Value<'_>> {
        self.fields()
            .filter(|(key, _)| *key == name)
            .last()
            .map(|(_, value)| value)
    }

    pub fn fields(&self) -> impl Iterator<Item = (&str, Value<'_>)> {
        let mut input = Input(&self.bytes[self.kind.end..self.bytes.len() - 2]);
        std::iter::from_fn(move || input.field())
    }
}

struct Input<'a>(&'a [u8]);

impl<'a> Input<'a> {
    fn take(&mut self, count: usize) -> Option<&'a [u8]> {
        let (value, rest) = self.0.split_at_checked(count)?;
        self.0 = rest;
        Some(value)
    }

    fn byte(&mut self) -> Option<u8> {
        Some(*self.take(1)?.first()?)
    }

    fn integer(&mut self) -> Option<u64> {
        let mut value = 0;
        for shift in (0..64).step_by(7) {
            let byte = self.byte()?;
            if shift == 63 && byte > 1 {
                return None;
            }
            value |= u64::from(byte & 127) << shift;
            if byte < 128 {
                return (shift == 0 || byte != 0).then_some(value);
            }
        }
        None
    }

    fn label(&mut self) -> Option<&'a str> {
        let size = usize::from(self.byte()?);
        if size == 0 {
            return None;
        }
        std::str::from_utf8(self.take(size)?).ok()
    }

    fn blob(&mut self) -> Option<&'a [u8]> {
        let size = usize::try_from(self.integer()?).ok()?;
        self.take(size)
    }

    fn field(&mut self) -> Option<(&'a str, Value<'a>)> {
        let name = self.label()?;
        let value = match self.byte()? {
            tag @ 0..=1 => Value::Bool(tag == 1),
            2 => Value::Unsigned(self.integer()?),
            3 => {
                let value = self.integer()?;
                Value::Signed(((value >> 1) as i64) ^ -((value & 1) as i64))
            }
            4 => Value::Number(f64::from(f32::from_le_bytes(
                self.take(4)?.try_into().ok()?,
            ))),
            5 => Value::Number(f64::from_le_bytes(self.take(8)?.try_into().ok()?)),
            6 => Value::Text(std::str::from_utf8(self.blob()?).ok()?),
            7 => Value::Bytes(self.blob()?),
            _ => return None,
        };
        Some((name, value))
    }
}
