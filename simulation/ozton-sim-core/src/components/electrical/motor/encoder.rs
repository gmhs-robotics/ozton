//! The cartridge encoder counts shaft turns, including any travel lost to gear play.
//! Firmware offsets and direction are applied when reading a report.
use super::MotorState;
use crate::{
    SimRng,
    components::smart_port::{Link, Report, SmartPort},
    physics::SensorSnapshot,
};

#[derive(Default, Clone, Copy, Debug)]
pub struct EncoderSample {
    pub timestamp_ms: u32,
    shaft_rev: f64,
    shaft_rpm: f64,
}

impl MotorState {
    pub fn encoder_position(&self, sample: EncoderSample) -> f64 {
        let offset = self.position_rev - self.direction() * self.shaft_position_rev;
        let ticks = self.ticks_per_rev();
        ((sample.shaft_rev * self.direction() + offset) * ticks).round() / ticks
    }
    pub fn encoder_rpm(&self, sample: EncoderSample) -> f64 {
        sample.shaft_rpm * self.direction()
    }
}

pub(crate) struct Encoder {
    port: u8,
    link: Link,
    last: EncoderSample,
}
impl Encoder {
    pub fn new(port: u8, bus: SmartPort, rng: SimRng) -> Self {
        Self {
            port,
            link: bus.connect(rng),
            last: EncoderSample::default(),
        }
    }
    pub fn step(&mut self, now: u32, motor: &MotorState, out: &mut SensorSnapshot) {
        let elapsed = now.saturating_sub(self.last.timestamp_ms);
        if elapsed >= 10 {
            let ticks = motor.ticks_per_rev();
            let shaft_rev = (motor.shaft_position_rev * ticks).round() / ticks;
            self.last = EncoderSample {
                timestamp_ms: now,
                shaft_rev,
                shaft_rpm: (shaft_rev - self.last.shaft_rev) * 60_000. / f64::from(elapsed),
            };
            self.link.send(now, Report::Motor(self.last));
        }
        self.link.deliver(now, self.port, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn delayed_counts_preserve_capture_time_and_tare_does_not_change_speed() {
        let mut m = MotorState::new(crate::MotorGearset::Blue);
        let mut encoder = Encoder::new(
            1,
            SmartPort {
                latency_ms: 5,
                ..Default::default()
            },
            SimRng::new(2),
        );
        let mut out = SensorSnapshot::default();
        m.sync_shaft(0.0101, 61.);
        encoder.step(10, &m, &mut out);
        assert!(out.encoders.is_empty());
        encoder.step(15, &m, &mut out);
        let s = out.encoders[&1];
        assert_eq!(s.timestamp_ms, 10);
        assert_eq!(m.encoder_position(s), 0.01);
        m.set_position_rev(0.);
        assert_eq!(m.encoder_position(s), 0.);
        assert_eq!(m.encoder_rpm(s), 60.);
    }
}
