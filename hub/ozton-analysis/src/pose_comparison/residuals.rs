use serde_json::{json, Value};

use super::{stream::Pose, wrap};
use crate::analysis::stats;

#[derive(Default)]
pub(super) struct Errors {
    x: Vec<[f64; 2]>,
    y: Vec<[f64; 2]>,
    translation: Vec<[f64; 2]>,
    heading: Vec<[f64; 2]>,
    sum_squared_translation: f64,
}

impl Errors {
    pub(super) fn push(&mut self, time: f64, left: Pose, right: Pose) -> Result<(), String> {
        let x = left.x - right.x;
        let y = left.y - right.y;
        let translation = x.hypot(y);
        // Existing statistics square residuals and sum over all matches.
        self.sum_squared_translation += translation.powi(2);
        if !self.sum_squared_translation.is_finite() {
            return Err("Pose residual exceeds the numeric range for statistics".into());
        }
        self.x.push([time, x]);
        self.y.push([time, y]);
        self.translation.push([time, translation]);
        self.heading
            .push([time, wrap(left.heading - right.heading).abs()]);
        Ok(())
    }

    pub(super) fn report(self) -> Value {
        json!({
            "direction": "left_minus_right",
            "x_m": stats(&self.x),
            "y_m": stats(&self.y),
            "translation_m": stats(&self.translation),
            "absolute_heading_rad": stats(&self.heading)
        })
    }
}
