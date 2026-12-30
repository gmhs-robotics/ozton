use ozton_scene::resolution::{Missing, Origin};

use super::{
    alignment::{in_range, micros, pose},
    ClockMap, Tab,
};
use crate::Form;

pub(super) fn inspect(
    ui: &mut Form,
    clock: ClockMap,
    time: Option<i64>,
    other: &Tab,
    primary: &Tab,
    observed: Option<[f64; 3]>,
) {
    let history = other.history();
    let aligned = time.and_then(|t| in_range(clock, t, history.as_ref()?));
    let elapsed = micros(aligned.unwrap_or_else(|| other.cursor()));
    let active = history
        .as_ref()
        .and_then(|s| s.input.as_ref())
        .filter(|info| info.clock == Some(clock))
        .and_then(|info| info.clock_at(elapsed))
        .unwrap_or(clock);
    if let Some(t) = active.session_us(elapsed) {
        let offset = i128::from(t) - i128::from(elapsed);
        ui.readout("Clock offset", format!("{:+.3} s", offset as f64 / 1e6));
    }
    let bound = active.uncertainty_us(elapsed);
    ui.readout(
        "Clock uncertainty",
        bound.map_or_else(|| "Unknown".to_string(), |us| format!("±{us} µs")),
    );
    if !primary.compatible(other) || time.is_none() {
        return;
    }
    let (Some(history), Some(t)) = (history, aligned) else {
        ui.weak("No coverage at this time");
        return;
    };
    let (p, evidence) = match pose(&history, t, primary.replay.policy) {
        Ok(sample) => sample,
        Err(Missing::Stale { age_s }) => {
            ui.weak(format!("Stale pose · {age_s:.3} s old"));
            return;
        }
        Err(Missing::Discontinuity) => {
            ui.weak("Gap in pose history");
            return;
        }
        Err(_) => {
            ui.weak("No registered pose at this time");
            return;
        }
    };
    ui.readout("Pose", super::super::tab::pose_label(&evidence));
    let origin = match evidence.origin {
        Origin::Recorded => "Recorded",
        Origin::Interpolated => "Interpolated",
        Origin::Kinematics => "Kinematics",
        Origin::Predicted => "Predicted",
    };
    ui.readout(origin, format!("{:.1} ms old", evidence.age_s * 1000.));
    if let Some(q) = observed {
        let angle = p[2] - q[2];
        ui.readout(
            "Difference",
            format!(
                "{:.3} m · {:.1}°",
                (p[0] - q[0]).hypot(p[1] - q[1]),
                angle.sin().atan2(angle.cos()).to_degrees()
            ),
        );
    }
}
