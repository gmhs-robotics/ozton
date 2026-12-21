use std::collections::VecDeque;

use serde::Deserialize;

// At the companion's typical 5 uploads/second this covers 30 minutes.
const MAX_SAMPLES: usize = 9000;

#[derive(Clone, Debug, Deserialize)]
pub(crate) struct RobotReference {
    pub lock_id: String,
    pub tag_id: u16,
    pub capture_unix_us: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub confidence: f32,
    pub reprojection_rmse_px: f32,
}

impl RobotReference {
    pub(super) fn valid(&self) -> bool {
        self.lock_id.len() == 36
            && self.lock_id.bytes().enumerate().all(|(index, byte)| {
                if [8, 13, 18, 23].contains(&index) {
                    byte == b'-'
                } else {
                    byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte)
                }
            })
            && (200..=255).contains(&self.tag_id)
            && (1..=(1_u64 << 53)).contains(&self.capture_unix_us)
            && self.x_m.is_finite()
            && self.y_m.is_finite()
            && (-std::f32::consts::PI..=std::f32::consts::PI).contains(&self.heading_rad)
            && (0.0..=1.0).contains(&self.confidence)
            && self.reprojection_rmse_px.is_finite()
            && self.reprojection_rmse_px >= 0.0
    }
}

#[derive(Clone, Default)]
pub(crate) struct ReferenceTrace {
    pub origin_us: u64,
    pub samples: VecDeque<RobotReference>,
    last_frame: u64,
}

impl ReferenceTrace {
    pub(super) fn accepts(&self, reference: &RobotReference, frame: u64) -> bool {
        frame > self.last_frame
            && self.samples.back().is_none_or(|last| {
                last.lock_id != reference.lock_id
                    || (last.tag_id == reference.tag_id
                        && last.capture_unix_us < reference.capture_unix_us)
            })
    }

    pub(super) fn append(&mut self, reference: RobotReference, frame: u64) {
        if self.samples.back().is_none_or(|last| last.lock_id != reference.lock_id) {
            self.samples.clear();
            self.origin_us = reference.capture_unix_us;
        }
        if self.samples.len() == MAX_SAMPLES {
            self.samples.pop_front();
        }
        self.samples.push_back(reference);
        self.last_frame = frame;
    }

    pub fn elapsed(&self, sample: &RobotReference) -> f64 {
        (sample.capture_unix_us - self.origin_us) as f64 / 1_000_000.0
    }
}
