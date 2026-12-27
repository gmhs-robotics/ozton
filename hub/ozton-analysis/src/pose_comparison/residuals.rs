use serde_json::{json, Value};

use super::{seconds, wrap, Sample};
use crate::analysis::stats;

struct Peak {
    error: f64,
    timestamps_us: [i128; 2],
    untrusted: [bool; 2],
    right_interpolated: bool,
}

impl Peak {
    fn record(slot: &mut Option<Self>, error: f64, [left, right]: [Sample; 2], interpolated: bool) {
        if slot.as_ref().is_none_or(|peak| error > peak.error) {
            *slot = Some(Self {
                error,
                timestamps_us: [left.time_us, right.time_us],
                untrusted: [!left.trusted, !right.trusted],
                right_interpolated: interpolated,
            });
        }
    }

    fn report(&self, [left_origin, right_origin]: [i128; 2]) -> Value {
        json!({
            "left_time_s": seconds(self.timestamps_us[0] - left_origin),
            "right_time_s": seconds(self.timestamps_us[1] - right_origin),
            "left_untrusted": self.untrusted[0],
            "right_untrusted": self.untrusted[1],
            "right_interpolated": self.right_interpolated
        })
    }
}

#[derive(Default)]
pub(super) struct Errors {
    x: Vec<[f64; 2]>,
    y: Vec<[f64; 2]>,
    translation: Vec<[f64; 2]>,
    heading: Vec<[f64; 2]>,
    sum_squared_translation: f64,
    translation_peak: Option<Peak>,
    heading_peak: Option<Peak>,
}

impl Errors {
    pub(super) fn push(
        &mut self,
        time: f64,
        samples: [Sample; 2],
        right_interpolated: bool,
    ) -> Result<(), crate::AnalysisError> {
        let [left, right] = samples.map(|sample| sample.pose);
        let x = left.x - right.x;
        let y = left.y - right.y;
        let translation = x.hypot(y);
        let heading = wrap(left.heading - right.heading).abs();
        // Existing statistics square residuals and sum over all matches.
        self.sum_squared_translation += translation.powi(2);
        if !self.sum_squared_translation.is_finite() {
            return Err("Pose residual exceeds the numeric range for statistics".into());
        }
        self.x.push([time, x]);
        self.y.push([time, y]);
        self.translation.push([time, translation]);
        self.heading.push([time, heading]);
        Peak::record(
            &mut self.translation_peak,
            translation,
            samples,
            right_interpolated,
        );
        Peak::record(&mut self.heading_peak, heading, samples, right_interpolated);
        Ok(())
    }

    pub(super) fn report(self, session_origins: [i128; 2]) -> Value {
        json!({
            "direction": "left_minus_right",
            "x_m": stats(&self.x),
            "y_m": stats(&self.y),
            "translation_m": stats(&self.translation),
            "absolute_heading_rad": stats(&self.heading),
            "peaks": {
                "translation_m": self.translation_peak.map(|peak| peak.report(session_origins)),
                "absolute_heading_rad": self.heading_peak.map(|peak| peak.report(session_origins))
            }
        })
    }
}
