//! The cartridge encoder counts shaft turns, including any travel lost to gear play.
//! Firmware offsets and direction are applied when reading a report.
use super::MotorState;
use crate::{
    SimRng,
    components::{
        sensors::state::SensorSnapshot,
        smart_port::{Link, Report, SmartPort},
    },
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

pub struct Encoder {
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
