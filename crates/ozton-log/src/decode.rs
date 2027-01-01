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
    (4..=MAX_PAYLOAD).contains(&len).then_some(PREFIX + len + 2)
}
