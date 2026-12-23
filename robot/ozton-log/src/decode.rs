use super::{MAX_PAYLOAD, PREFIX, SYNC, Value, crc, packed, schema};

/// One validated packet. Keep the original frame when capturing USB telemetry.
pub struct Packet {
    bytes: Vec<u8>,
    micros: u64,
    stream: super::StreamId,
    kind_start: usize,
    kind_end: usize,
    kind_id: u64,
}

impl Packet {
    pub fn from_frame(frame: &[u8]) -> Option<Self> {
        if !frame.starts_with(&SYNC) || frame_len(frame)? != frame.len() {
            return None;
        }
        Self::from_sized_frame(frame)
    }

    fn from_sized_frame(frame: &[u8]) -> Option<Self> {
        let checksum = frame.len() - 2;
        let expected = u16::from_le_bytes([frame[checksum], frame[checksum + 1]]);
        if crc(&frame[SYNC.len()..checksum]) != expected {
            return None;
        }
        let (stream, micros, kind_id, kind_start, kind_end) = metadata(&frame[PREFIX..checksum])?;
        Some(Self {
            bytes: frame.to_vec(),
            micros,
            stream,
            kind_start: PREFIX + kind_start,
            kind_end: PREFIX + kind_end,
            kind_id,
        })
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub fn stream_id(&self) -> super::StreamId {
        self.stream
    }

    pub fn micros(&self) -> Option<u64> {
        (self.micros != u64::MAX).then_some(self.micros)
    }

    pub fn kind(&self) -> &str {
        if self.kind_id != 0 {
            schema::kind(if self.kind_id >= packed::PACKED {
                self.kind_id - packed::PACKED
            } else {
                self.kind_id
            })
            .unwrap_or_default()
        } else {
            std::str::from_utf8(&self.bytes[self.kind_start..self.kind_end]).unwrap_or_default()
        }
    }

    pub fn robot_pose(&self) -> Option<super::RobotPose> {
        if self.kind() != "ROBOT_POSE" {
            return None;
        }
        super::RobotPose::from_fields(|key| {
            self.fields()
                .filter(|(name, _)| *name == key)
                .map(|(_, value)| value)
                .last()
        })
    }

    pub fn fields(&self) -> impl Iterator<Item = (&str, Value<'_>)> {
        let mut input = &self.bytes[self.kind_end..self.bytes.len() - 2];
        let layout = if self.kind_id >= packed::PACKED {
            packed::layout(self.kind_id - packed::PACKED)
        } else {
            None
        };
        let mut position = 0;
        std::iter::from_fn(move || {
            if let Some(layout) = layout {
                let &(key, ty) = layout.get(position)?;
                position += 1;
                Some((key, packed::read_value(&mut input, ty)?))
            } else {
                field(&mut input)
            }
        })
    }
}

/// Incremental recovery from a stream that may also carry human console output.
#[derive(Default)]
pub struct Decoder {
    buffer: Vec<u8>,
    offset: usize,
    corrupt: usize,
    discarded: u64,
    eof: bool,
}

impl Decoder {
    pub fn push(&mut self, input: &[u8]) {
        if self.offset != 0 {
            self.buffer.copy_within(self.offset.., 0);
            self.buffer.truncate(self.buffer.len() - self.offset);
            self.offset = 0;
        }
        self.buffer.extend_from_slice(input);
    }

    pub fn corrupt(&self) -> usize {
        self.corrupt
    }

    pub fn trailing(&self) -> bool {
        self.trailing_bytes() != 0
    }

    /// Bytes skipped during resynchronization, including rejected frame candidates.
    pub fn discarded_bytes(&self) -> u64 {
        self.discarded
    }

    /// Bytes still buffered. After draining at EOF, this is an incomplete tail.
    pub fn trailing_bytes(&self) -> usize {
        self.buffer.len() - self.offset
    }

    /// At EOF a damaged length must not hide a complete frame later in the buffer.
    pub fn end_input(&mut self) {
        self.eof = true;
    }

    fn discard(&mut self, count: usize) {
        self.offset += count;
        self.discarded = self.discarded.saturating_add(count as u64);
    }
}

impl Iterator for Decoder {
    type Item = Packet;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let input = &self.buffer[self.offset..];
            let Some(start) = input.windows(SYNC.len()).position(|window| window == SYNC) else {
                let keep = (1..SYNC.len())
                    .rev()
                    .find(|&len| input.ends_with(&SYNC[..len]))
                    .unwrap_or_default();
                self.discard(input.len() - keep);
                return None;
            };
            self.discard(start);
            let input = &self.buffer[self.offset..];
            if input.len() < PREFIX {
                return None;
            }
            if let Some(end) = frame_len(input) {
                if input.len() < end {
                    if !self.eof
                        || !input[SYNC.len()..]
                            .windows(SYNC.len())
                            .any(|next| next == SYNC)
                    {
                        return None;
                    }
                } else if let Some(packet) = Packet::from_sized_frame(&input[..end]) {
                    self.offset += end;
                    return Some(packet);
                }
            }
            self.corrupt = self.corrupt.saturating_add(1);
            self.discard(1);
        }
    }
}

fn frame_len(input: &[u8]) -> Option<usize> {
    let len = usize::from(u16::from_le_bytes(
        input.get(SYNC.len()..PREFIX)?.try_into().ok()?,
    ));
    (3..=MAX_PAYLOAD).contains(&len).then_some(PREFIX + len + 2)
}

fn metadata(mut input: &[u8]) -> Option<(super::StreamId, u64, u64, usize, usize)> {
    let len = input.len();
    let stream = varint(&mut input)?;
    let micros = varint(&mut input)?.wrapping_sub(1);
    let kind_id = varint(&mut input)?;
    let kind_start = if kind_id == 0 {
        let start = len - input.len() + 1;
        label(&mut input)?;
        start
    } else {
        schema::kind(if kind_id >= packed::PACKED {
            kind_id - packed::PACKED
        } else {
            kind_id
        })?;
        len - input.len()
    };
    let kind_end = len - input.len();
    if kind_id >= packed::PACKED {
        for &(_, ty) in packed::layout(kind_id - packed::PACKED)? {
            packed::read_value(&mut input, ty)?;
        }
        if !input.is_empty() {
            return None;
        }
    } else {
        while !input.is_empty() {
            field(&mut input)?;
        }
    }
    Some((stream, micros, kind_id, kind_start, kind_end))
}

pub(super) fn varint(input: &mut &[u8]) -> Option<u64> {
    let mut value = 0u64;
    for shift in (0..=63).step_by(7) {
        let byte = *input.split_off_first()?;
        if shift == 63 && byte > 1 {
            return None;
        }
        value |= u64::from(byte & 0x7f) << shift;
        if byte & 0x80 == 0 {
            return Some(value);
        }
    }
    None
}

fn label<'a>(input: &mut &'a [u8]) -> Option<&'a str> {
    let len = usize::from(*input.split_off_first()?);
    let name = std::str::from_utf8(input.split_off(..len)?).ok()?;
    (!name.is_empty()).then_some(name)
}

fn field<'a>(input: &mut &'a [u8]) -> Option<(&'a str, Value<'a>)> {
    let header = varint(input)?;
    let id = header >> 3;
    let key = if id == 0 {
        label(input)?
    } else {
        schema::key(id)?
    };
    let value = match header & 7 {
        0 => {
            let len = usize::try_from(varint(input)?).ok()?;
            Value::Text(std::str::from_utf8(input.split_off(..len)?).ok()?)
        }
        1 => Value::Bool(false),
        2 => Value::Bool(true),
        3 => Value::Unsigned(varint(input)?),
        4 => {
            let n = varint(input)?;
            Value::Signed(((n >> 1) as i64) ^ -((n & 1) as i64))
        }
        5 => Value::Number(f64::from_le_bytes(input.split_off(..8)?.try_into().ok()?)),
        6 => Value::Number(f64::from(f32::from_le_bytes(
            input.split_off(..4)?.try_into().ok()?,
        ))),
        7 => match varint(input)? {
            0 => {
                let len = usize::try_from(varint(input)?).ok()?;
                Value::Bytes(input.split_off(..len)?)
            }
            symbol => Value::Text(schema::symbol(symbol)?),
        },
        _ => return None,
    };
    Some((key, value))
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate as wire;

    #[test]
    fn compact_known_fields_preserve_values_and_extensions() {
        let mut bytes = Vec::new();
        let fields = [
            ("x_m", Value::Number(1.25)),
            ("y_m", Value::Number(1.234567890123)),
            ("source", Value::Text("estimate")),
            ("port", Value::Unsigned(21)),
            ("index", Value::Signed(i64::MIN)),
            ("custom_key", Value::Text("arbitrary")),
            ("binary", Value::Bytes(&[0, 0xff, 0xd3, 5])),
            ("trusted", Value::Bool(true)),
        ];
        wire::encode(
            &mut bytes,
            "LOCALIZATION_POSE",
            Some(Duration::from_micros(1000)),
            fields,
        )
        .unwrap();
        assert!(bytes.len() < 85);
        let mut decoder = Decoder::default();
        decoder.push(&bytes);
        let packet = decoder.next().unwrap();
        assert_eq!(packet.kind(), "LOCALIZATION_POSE");
        assert_eq!(packet.micros(), Some(1000));
        assert_eq!(packet.fields().collect::<Vec<_>>(), fields);
    }

    #[test]
    fn recovers_after_console_output_and_a_corrupt_frame_across_reads() {
        let mut sample = Vec::new();
        let fields = [("x", Value::Number(-1.25)), ("trusted", Value::Bool(true))];
        wire::encode(
            &mut sample,
            "POSE",
            Some(Duration::from_micros(390)),
            fields,
        )
        .unwrap();
        let mut damaged = sample.clone();
        damaged[PREFIX] ^= 0x20;
        let mut stream = Decoder::default();
        stream.push(b"VEX user stdout\r\n");
        stream.push(&damaged);
        stream.push(&sample[..1]);
        assert!(stream.next().is_none());
        assert_eq!(stream.trailing_bytes(), 1);
        stream.push(&sample[1..]);
        let packet = stream.next().unwrap();
        assert_eq!(packet.kind(), "POSE");
        assert_eq!(packet.micros(), Some(390));
        assert_eq!(packet.fields().collect::<Vec<_>>(), fields);
        assert_eq!(stream.corrupt(), 1);
        assert_eq!(
            stream.discarded_bytes(),
            (b"VEX user stdout\r\n".len() + damaged.len()) as u64
        );
        assert_eq!(stream.trailing_bytes(), 0);
    }

    #[test]
    fn recovers_at_eof_when_a_corrupt_length_hides_the_next_frame() {
        let mut sample = Vec::new();
        wire::encode(&mut sample, "POSE", None, [("x", Value::Number(1.0))]).unwrap();
        let mut damaged = sample.clone();
        damaged[SYNC.len()..PREFIX].copy_from_slice(&(MAX_PAYLOAD as u16).to_le_bytes());

        let mut stream = Decoder::default();
        stream.push(&damaged);
        stream.push(&sample);
        stream.push(&sample[..PREFIX + 1]);
        assert!(stream.next().is_none());
        stream.end_input();
        assert_eq!(stream.next().unwrap().bytes(), sample);
        assert!(stream.next().is_none());
        assert_eq!(stream.corrupt(), 1);
        assert!(stream.trailing());
        assert_eq!(stream.trailing_bytes(), PREFIX + 1);
        assert_eq!(stream.discarded_bytes(), damaged.len() as u64);
    }
}
