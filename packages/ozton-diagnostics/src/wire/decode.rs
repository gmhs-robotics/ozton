use super::{MAX_PAYLOAD, PREFIX, SYNC, Value, crc};

/// One validated packet. Keep the original frame when capturing USB telemetry.
pub struct Packet {
    bytes: Vec<u8>,
    micros: u64,
    kind_end: usize,
}

impl Packet {
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub fn micros(&self) -> Option<u64> {
        (self.micros != u64::MAX).then_some(self.micros)
    }

    pub fn kind(&self) -> &str {
        std::str::from_utf8(&self.bytes[PREFIX + 9..self.kind_end]).unwrap_or_default()
    }

    pub fn fields(&self) -> impl Iterator<Item = (&str, Value<'_>)> {
        let mut input = &self.bytes[self.kind_end..self.bytes.len() - 2];
        std::iter::from_fn(move || field(&mut input))
    }
}

/// Incremental recovery from a stream that may also carry human console output.
#[derive(Default)]
pub struct Decoder {
    buffer: Vec<u8>,
    corrupt: usize,
    eof: bool,
}

impl Decoder {
    pub fn push(&mut self, input: &[u8]) {
        self.buffer.extend_from_slice(input);
    }

    pub fn corrupt(&self) -> usize {
        self.corrupt
    }

    pub fn trailing(&self) -> bool {
        !self.buffer.is_empty()
    }

    /// At EOF a damaged length must not hide a complete frame later in the buffer.
    pub fn end_input(&mut self) {
        self.eof = true;
    }
}

impl Iterator for Decoder {
    type Item = Packet;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let Some(start) = self
                .buffer
                .windows(SYNC.len())
                .position(|window| window == SYNC)
            else {
                let keep = (1..SYNC.len())
                    .rev()
                    .find(|&len| self.buffer.ends_with(&SYNC[..len]))
                    .unwrap_or_default();
                self.buffer.drain(..self.buffer.len() - keep);
                return None;
            };
            self.buffer.drain(..start);
            if self.buffer.len() < PREFIX {
                return None;
            }
            let len = usize::from(u16::from_le_bytes([
                self.buffer[PREFIX - 2],
                self.buffer[PREFIX - 1],
            ]));
            let end = PREFIX + len + 2;
            if (9..=MAX_PAYLOAD).contains(&len) {
                if self.buffer.len() < end {
                    if !self.eof
                        || !self.buffer[SYNC.len()..]
                            .windows(SYNC.len())
                            .any(|next| next == SYNC)
                    {
                        return None;
                    }
                } else {
                    let expected = u16::from_le_bytes([self.buffer[end - 2], self.buffer[end - 1]]);
                    if crc(&self.buffer[SYNC.len()..end - 2]) == expected
                        && let Some((micros, kind_end)) = metadata(&self.buffer[PREFIX..end - 2])
                    {
                        return Some(Packet {
                            bytes: self.buffer.drain(..end).collect(),
                            micros,
                            kind_end: PREFIX + kind_end,
                        });
                    }
                }
            }
            self.corrupt += 1;
            self.buffer.drain(..1);
        }
    }
}

fn metadata(mut input: &[u8]) -> Option<(u64, usize)> {
    let micros = u64::from_le_bytes(input.split_off(..8)?.try_into().ok()?);
    let kind_end = 9 + label(&mut input)?.len();
    while !input.is_empty() {
        field(&mut input)?;
    }
    Some((micros, kind_end))
}

fn label<'a>(input: &mut &'a [u8]) -> Option<&'a str> {
    let len = usize::from(*input.split_off_first()?);
    let name = std::str::from_utf8(input.split_off(..len)?).ok()?;
    (!name.is_empty()).then_some(name)
}

fn field<'a>(input: &mut &'a [u8]) -> Option<(&'a str, Value<'a>)> {
    let key = label(input)?;
    let value = match *input.split_off_first()? {
        0 => {
            let len = usize::from(u16::from_le_bytes(input.split_off(..2)?.try_into().ok()?));
            Value::Text(std::str::from_utf8(input.split_off(..len)?).ok()?)
        }
        1 => Value::Bool(false),
        2 => Value::Bool(true),
        3 => Value::Unsigned(u64::from_le_bytes(input.split_off(..8)?.try_into().ok()?)),
        4 => Value::Signed(i64::from_le_bytes(input.split_off(..8)?.try_into().ok()?)),
        5 => Value::Number(f64::from_le_bytes(input.split_off(..8)?.try_into().ok()?)),
        _ => return None,
    };
    Some((key, value))
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::wire;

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
        stream.push(&sample[..2]);
        assert!(stream.next().is_none());
        stream.push(&sample[2..]);
        let packet = stream.next().unwrap();
        assert_eq!(packet.kind(), "POSE");
        assert_eq!(packet.micros(), Some(390));
        assert_eq!(packet.fields().collect::<Vec<_>>(), fields);
        assert_eq!(stream.corrupt(), 1);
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
    }
}
