//! Sample the committed filter at the localization frame's robot timestamp.

use std::time::Duration;

use ozton_diagnostics::serial::{Frame, Level};
use ozton_log::{Value, mcl};

use crate::{Correction, DistanceReset, Localizer, Update};

const INTERVAL: Duration = Duration::from_millis(200);

#[derive(Default)]
pub(super) struct Sampler {
    last: Option<Duration>,
    bytes: Vec<u8>,
}

impl Sampler {
    pub(super) fn record(&mut self, frame: Frame, update: &Update, localizer: &Localizer<'_>) {
        if update.reset != DistanceReset::Idle
            || self
                .last
                .is_some_and(|last| frame.time.checked_sub(last).is_some_and(|dt| dt < INTERVAL))
        {
            return;
        }
        let Some(filter) = localizer.mcl_filter() else {
            return;
        };
        let status = match update.correction {
            Correction::Accepted => "accepted",
            Correction::Shadow => "shadow",
            Correction::Rejected => "rejected",
            Correction::None => "predicted",
        };
        // A rejected transaction leaves the prediction intact. Its candidate
        // and any earlier observation's resampling buffer are both irrelevant.
        let packed = match update.correction {
            Correction::Accepted | Correction::Shadow => pack(&mut self.bytes, filter.posterior()),
            Correction::Rejected | Correction::None => pack(&mut self.bytes, filter.particles()),
        };
        if packed {
            self.last = Some(frame.time);
            frame.typed(
                Level::Trace,
                mcl::KIND,
                [
                    ("version", Value::Unsigned(mcl::VERSION)),
                    ("status", Value::Text(status)),
                    ("particles", Value::Bytes(&self.bytes)),
                ],
            );
        }
    }
}

fn pack(
    bytes: &mut Vec<u8>,
    particles: impl ExactSizeIterator<Item = (ozton_math::geometry::Pose, f64)>,
) -> bool {
    mcl::encode(
        bytes,
        particles.map(|(pose, weight)| mcl::Particle {
            x_m: pose.position.x as f32,
            y_m: pose.position.y as f32,
            heading_rad: pose.heading.value as f32,
            weight: weight as f32,
        }),
    )
}

#[cfg(test)]
mod tests;
