//! Field object observations, in right-forward-up coordinates and SI units.
#[derive(Clone, Copy, Debug, Default)]
pub struct FieldObject {
    pub kind_code: u8,
    pub variant: u8,
    pub active: bool,
    pub moved: bool,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    pub quat_mq: [f32; 4],
}

impl FieldObject {
    const WIRE_LEN: usize = 32;

    pub fn batch_len(count: u16) -> usize {
        2 + usize::from(count) * Self::WIRE_LEN
    }

    pub fn encode_batch(pieces: &[Self]) -> Vec<u8> {
        let count = u16::try_from(pieces.len()).unwrap_or(u16::MAX);
        let mut payload = Vec::with_capacity(Self::batch_len(count));
        payload.extend_from_slice(&count.to_le_bytes());
        for p in pieces.iter().take(usize::from(count)) {
            let kind_flags = (p.kind_code & 0x7F) | if p.active { 0x80 } else { 0x00 };
            let moved_flag = u16::from(p.moved);
            payload.push(kind_flags);
            payload.push(p.variant);
            payload.extend_from_slice(&moved_flag.to_le_bytes());
            payload.extend_from_slice(&p.x_m.to_le_bytes());
            payload.extend_from_slice(&p.y_m.to_le_bytes());
            payload.extend_from_slice(&p.z_m.to_le_bytes());
            for comp in p.quat_mq {
                payload.extend_from_slice(&comp.to_le_bytes());
            }
        }
        payload
    }

    pub fn decode_batch(b: &[u8]) -> Vec<Self> {
        if b.len() < 2 {
            return Vec::new();
        }
        let count = u16::from_le_bytes([b[0], b[1]]) as usize;
        let avail = (b.len() - 2) / Self::WIRE_LEN;
        let n = count.min(avail);
        let mut out = Vec::with_capacity(n);
        let f32_at =
            |s: &[u8], i: usize| f32::from_le_bytes(s[i..i + 4].try_into().unwrap_or([0; 4]));
        for idx in 0..n {
            let rec = &b[2 + idx * Self::WIRE_LEN..2 + (idx + 1) * Self::WIRE_LEN];
            let kind_flags = rec[0];
            out.push(Self {
                kind_code: kind_flags & 0x7F,
                variant: rec[1],
                active: (kind_flags & 0x80) != 0,
                moved: u16::from_le_bytes([rec[2], rec[3]]) != 0,
                x_m: f32_at(rec, 4),
                y_m: f32_at(rec, 8),
                z_m: f32_at(rec, 12),
                quat_mq: [
                    f32_at(rec, 16),
                    f32_at(rec, 20),
                    f32_at(rec, 24),
                    f32_at(rec, 28),
                ],
            });
        }
        out
    }
}
