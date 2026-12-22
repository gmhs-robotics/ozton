//! Binary USB envelope. The V5 controller FIFO can append NUL padding;
//! reserve NUL, escape it on the wire, and delimit independently of USB reads.
//! The recovered packet is exactly the SD packet, including its CRC.
use super::{MAX_PAYLOAD, PREFIX, Packet};

const DELIMITER: u8 = 0xfe;
const ESCAPE: u8 = 0xff;

/// Encode a canonical frame as a zero-free binary transport envelope.
pub fn wrap(frame: &[u8], out: &mut Vec<u8>) {
    out.clear();
    out.push(DELIMITER);
    for &byte in frame {
        match byte {
            0 => out.extend_from_slice(&[ESCAPE, 1]),
            DELIMITER => out.extend_from_slice(&[ESCAPE, 2]),
            ESCAPE => out.extend_from_slice(&[ESCAPE, 3]),
            _ => out.push(byte),
        }
    }
    out.push(DELIMITER);
}

#[derive(Default)]
pub struct Receiver {
    bytes: Vec<u8>,
    started: bool,
    escaped: bool,
    pub rejected: u64,
}

impl Receiver {
    /// Accept arbitrary chunks. Only complete CRC-validated frames are emitted.
    pub fn push(&mut self, input: &[u8], mut packet: impl FnMut(Packet)) {
        for &byte in input {
            if byte == 0 {
                continue;
            } // controller FIFO padding
            if byte == DELIMITER {
                if self.started && (!self.bytes.is_empty() || self.escaped) {
                    if !self.escaped
                        && let Some(frame) = Packet::from_frame(&self.bytes)
                    {
                        packet(frame);
                    } else {
                        self.rejected = self.rejected.saturating_add(1);
                    }
                }
                self.started = true;
                self.escaped = false;
                self.bytes.clear();
                continue;
            }
            if !self.started {
                continue;
            }
            if self.escaped {
                self.escaped = false;
                match byte {
                    1 => self.bytes.push(0),
                    2 => self.bytes.push(DELIMITER),
                    3 => self.bytes.push(ESCAPE),
                    _ => {
                        self.started = false;
                        self.rejected = self.rejected.saturating_add(1);
                    }
                }
            } else if byte == ESCAPE {
                self.escaped = true;
            } else {
                self.bytes.push(byte);
            }
            if self.bytes.len() > PREFIX + MAX_PAYLOAD + 2 {
                self.started = false;
                self.bytes.clear();
                self.rejected = self.rejected.saturating_add(1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{FILE_HEADER, Value, encode};
    #[test]
    fn arbitrary_chunks_padding_and_corruption_preserve_sd_bytes() {
        let mut frame = Vec::new();
        encode(
            &mut frame,
            "TEST",
            None,
            [("value", Value::Unsigned(0xfffe00))],
        )
        .unwrap();
        let mut envelope = Vec::new();
        wrap(&frame, &mut envelope);
        assert!(!envelope.contains(&0));
        let mut damaged = envelope.clone();
        damaged[2] ^= 0x20;
        let mut receiver = Receiver::default();
        let mut capture = FILE_HEADER.to_vec();
        for chunk in damaged.chunks(3).chain(envelope.chunks(2)) {
            receiver.push(chunk, |p| capture.extend_from_slice(p.bytes()));
            receiver.push(&[0, 0], |_| panic!("padding emitted a packet"));
        }
        assert_eq!(&capture[FILE_HEADER.len()..], frame.as_slice());
        assert_eq!(receiver.rejected, 1);
    }

    #[test]
    fn rejects_envelopes_without_exactly_one_complete_frame() {
        let mut frame = Vec::new();
        encode(&mut frame, "POSE", None, [("x", Value::Number(1.0))]).unwrap();
        let mut receiver = Receiver::default();
        let mut envelope = Vec::new();
        let mut two_frames = frame.clone();
        two_frames.extend_from_slice(&frame);
        wrap(&two_frames, &mut envelope);
        receiver.push(&envelope, |_| panic!("accepted two frames in one envelope"));
        receiver.push(&[DELIMITER, ESCAPE, DELIMITER], |_| {
            panic!("accepted a dangling escape");
        });
        assert_eq!(receiver.rejected, 2);

        wrap(&frame, &mut envelope);
        let mut recovered = Vec::new();
        receiver.push(&envelope, |packet| {
            recovered.extend_from_slice(packet.bytes());
        });
        assert_eq!(recovered, frame);
    }
}
