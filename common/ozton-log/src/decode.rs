use super::{MAX_PAYLOAD, PREFIX, SYNC};
use crate::Packet;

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

pub(super) fn frame_len(input: &[u8]) -> Option<usize> {
    let len = usize::from(u16::from_le_bytes(
        input.get(SYNC.len()..PREFIX)?.try_into().ok()?,
    ));
    (8..=MAX_PAYLOAD).contains(&len).then_some(PREFIX + len + 2)
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::{self as wire, Value, crc};

    #[test]
    fn event_preserves_values_and_extensions() {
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
        assert_eq!(&bytes[PREFIX + 4..PREFIX + 8], b"OZFB");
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
    fn rejects_invalid_flatbuffer_even_with_valid_envelope() {
        let mut bytes = Vec::new();
        wire::encode(&mut bytes, "POSE", None, [("x", Value::Number(1.0))]).unwrap();
        bytes[PREFIX..PREFIX + 4].fill(u8::MAX);
        let checksum = bytes.len() - 2;
        let corrected = crc(&bytes[SYNC.len()..checksum]);
        bytes[checksum..].copy_from_slice(&corrected.to_le_bytes());
        assert!(Packet::from_frame(&bytes).is_none());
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
