//! Packed field-coordinate particles in a single versioned OZLOG event.

pub const KIND: &str = "MCL_PARTICLES";
pub const VERSION: u64 = 1;
pub const MAX_PARTICLES: usize = 128;
const STRIDE: usize = 4 * size_of::<f32>();

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub weight: f32,
}

impl Particle {
    fn valid(self) -> bool {
        self.x_m.is_finite()
            && self.y_m.is_finite()
            && self.heading_rad.is_finite()
            && (0.0..=1.0).contains(&self.weight)
    }
}

// The normalized f64 filter weights are individually rounded to f32.
fn normalized(sum: f64) -> bool {
    (sum - 1.0).abs() <= f64::from(f32::EPSILON)
}

/// Pack a complete distribution into reusable storage. Never truncate a cloud.
pub fn encode(output: &mut Vec<u8>, particles: impl ExactSizeIterator<Item = Particle>) -> bool {
    output.clear();
    if !(1..=MAX_PARTICLES).contains(&particles.len()) {
        return false;
    }
    output.reserve(particles.len() * STRIDE);
    let mut sum = 0.0;
    for p in particles {
        if !p.valid() || output.len() == MAX_PARTICLES * STRIDE {
            output.clear();
            return false;
        }
        for value in [p.x_m, p.y_m, p.heading_rad, p.weight] {
            output.extend_from_slice(&value.to_le_bytes());
        }
        sum += f64::from(p.weight);
    }
    if !normalized(sum) {
        output.clear();
        return false;
    }
    true
}

/// Decode the `particles` bytes after checking the event's `version` against [VERSION].
pub fn decode(bytes: &[u8]) -> Option<Vec<Particle>> {
    let (rows, remainder) = bytes.as_chunks::<STRIDE>();
    if !remainder.is_empty() || !(1..=MAX_PARTICLES).contains(&rows.len()) {
        return None;
    }
    let mut particles = Vec::with_capacity(rows.len());
    let mut sum = 0.0;
    for row in rows {
        let (fields, _) = row.as_chunks::<4>();
        let particle = Particle {
            x_m: f32::from_le_bytes(fields[0]),
            y_m: f32::from_le_bytes(fields[1]),
            heading_rad: f32::from_le_bytes(fields[2]),
            weight: f32::from_le_bytes(fields[3]),
        };
        if !particle.valid() {
            return None;
        }
        sum += f64::from(particle.weight);
        particles.push(particle);
    }
    normalized(sum).then_some(particles)
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::{Decoder, Value};

    #[test]
    fn maximum_cloud_survives_fragmented_ozlog_event() -> std::io::Result<()> {
        let point = Particle {
            x_m: -1.25,
            y_m: 2.5,
            heading_rad: -0.75,
            weight: 1.0 / MAX_PARTICLES as f32,
        };
        let mut bytes = Vec::new();
        assert!(encode(
            &mut bytes,
            std::iter::repeat_n(point, MAX_PARTICLES)
        ));
        assert_eq!(&bytes[..4], &(-1.25_f32).to_le_bytes());
        let mut packet = Vec::new();
        crate::encode(
            &mut packet,
            KIND,
            Some(Duration::from_micros(123456)),
            [
                ("seq", Value::Unsigned(9)),
                ("level", Value::Text("TRACE")),
                ("version", Value::Unsigned(VERSION)),
                ("status", Value::Text("accepted")),
                ("particles", Value::Bytes(&bytes)),
            ],
        )?;
        let mut decoder = Decoder::default();
        for chunk in packet.chunks(127) {
            decoder.push(chunk);
        }
        let record = decoder.next().ok_or(std::io::ErrorKind::InvalidData)?;
        assert_eq!(record.kind(), KIND);
        assert_eq!(record.micros(), Some(123456));
        assert!(
            record
                .fields()
                .any(|field| field == ("version", Value::Unsigned(1)))
        );
        let cloud = record.fields().find_map(|field| match field {
            ("particles", Value::Bytes(bytes)) => decode(bytes),
            _ => None,
        });
        assert_eq!(cloud, Some(vec![point; MAX_PARTICLES]));
        assert!(decoder.next().is_none() && !decoder.trailing() && decoder.corrupt() == 0);
        Ok(())
    }

    #[test]
    fn reject_invalid_distributions() {
        assert!(decode(&[]).is_none());
        assert!(decode(&[0; STRIDE - 1]).is_none());
        assert!(decode(&[0; STRIDE * (MAX_PARTICLES + 1)]).is_none());
        for (index, value) in [
            (0, f32::NAN),
            (1, f32::INFINITY),
            (2, f32::NEG_INFINITY),
            (3, -0.1),
            (3, 0.0),
            (3, 0.9),
            (3, 1.1),
            (3, f32::NAN),
        ] {
            let mut row = [0.0_f32, 0.0, 0.0, 1.0];
            row[index] = value;
            let bytes: Vec<_> = row.into_iter().flat_map(f32::to_le_bytes).collect();
            assert!(decode(&bytes).is_none());
        }
    }
}
