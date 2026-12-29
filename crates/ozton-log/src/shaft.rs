//! One synchronized block of Smart Port feedback. Entries are little-endian,
//! with cumulative (unwrapped) angles in radians, radians/sec and volts.
pub const KIND: &str = "SHAFTS";
pub const FIELD: &str = "shafts_v1";
pub const PERIOD: core::time::Duration = core::time::Duration::from_millis(20);
const STRIDE: usize = 14;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub port: u8,
    pub rotation_sensor: bool,
    pub reversed: bool,
    pub position: f32,
    pub velocity: f32,
    pub voltage: f32,
}

impl Sample {
    pub fn append(self, block: &mut Vec<u8>) {
        block.push(self.port);
        block.push(u8::from(self.rotation_sensor) | (u8::from(self.reversed) << 1));
        for v in [self.position, self.velocity, self.voltage] {
            block.extend_from_slice(&v.to_le_bytes());
        }
    }
}

pub fn samples(block: &[u8]) -> impl Iterator<Item = Sample> + '_ {
    let (entries, tail) = block.as_chunks::<STRIDE>();
    entries.iter().filter_map(move |b| {
        if !tail.is_empty() || !(1..=21).contains(&b[0]) || b[1] > 3 {
            return None;
        }
        let read = |i: usize| f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        Some(Sample {
            port: b[0],
            rotation_sensor: b[1] & 1 != 0,
            reversed: b[1] & 2 != 0,
            position: read(2),
            velocity: read(6),
            voltage: read(10),
        })
    })
}

#[test]
fn multi_turn_port_feedback_is_atomic() {
    let mut data = Vec::new();
    let sample = Sample {
        port: 21,
        rotation_sensor: false,
        reversed: true,
        position: -123.5,
        velocity: 34.,
        voltage: 7.,
    };
    sample.append(&mut data);
    let sensor = Sample {
        port: 9,
        rotation_sensor: true,
        ..sample
    };
    sensor.append(&mut data);
    assert!(samples(&data).eq([sample, sensor]));
    data.pop();
    assert_eq!(samples(&data).count(), 0);
}
