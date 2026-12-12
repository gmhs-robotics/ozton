//! Fit coast deceleration and glide stopping curves from recorded `DRIVE` telemetry.
use std::collections::BTreeMap;

use serde_json::{json, Value};

use crate::log::Session;

const INCHES_PER_METRE: f64 = 1.0 / 0.0254;
const IDLE_VOLTS_THRESHOLD: f64 = 0.35;
const MIN_COAST_SPEED_MPS: f64 = 0.25;
const MIN_DECEL_MPS2: f64 = 0.05;

#[derive(Clone, Copy)]
struct DriveSample {
    t: f64,
    pos_m: f64,
    speed_mps: f64,
}

/// Analyzes zero/idle-command deceleration intervals in `DRIVE` logs (falling back to
/// low-voltage `MOTOR` frames) to fit `a_coast`, predicted glide distances, overshoot reversals,
/// and recommended `ozton_motion::StoppingConfig` parameters.
pub fn fit_coast(session: &Session) -> Result<Value, String> {
    let samples = extract_drive_samples(session)?;
    let motor_idle = idle_motor_intervals(session);

    let mut windows = Vec::new();
    let mut reversals = Vec::new();

    // Detect continuous deceleration intervals (`|v|` falling cleanly toward zero while uncommanded
    // when motor command rows are available, or any clean deceleration tail >= 80 ms).
    let mut i = 0usize;
    while i + 3 < samples.len() {
        let s0 = samples[i];
        let v0 = s0.speed_mps;
        if v0.abs() < MIN_COAST_SPEED_MPS {
            i += 1;
            continue;
        }
        let sign = v0.signum();
        let mut j = i;
        while j + 1 < samples.len() {
            let next = samples[j + 1];
            let dt = next.t - samples[j].t;
            if dt <= 0.0 || dt > 0.08 {
                break;
            }
            if !motor_idle.is_empty() && !is_idle(&motor_idle, next.t) {
                break;
            }
            if next.speed_mps * sign < 0.05
                || next.speed_mps.abs() > samples[j].speed_mps.abs() + 0.04
            {
                break;
            }
            j += 1;
        }

        let end = samples[j];
        let duration = end.t - s0.t;
        let dv = s0.speed_mps.abs() - end.speed_mps.abs();
        if j >= i + 3 && duration >= 0.08 && dv >= 0.15 {
            let decel = dv / duration;
            if decel >= MIN_DECEL_MPS2 && decel <= 12.0 {
                let travel_m = (end.pos_m - s0.pos_m).abs();
                let overshoot_m = measure_reversal(&samples, j, sign);
                reversals.push(overshoot_m);
                windows.push(json!({
                    "start_s": s0.t,
                    "end_s": end.t,
                    "initial_speed_mps": s0.speed_mps.abs(),
                    "final_speed_mps": end.speed_mps.abs(),
                    "travel_m": travel_m,
                    "decel_mps2": decel,
                    "reversal_overshoot_in": overshoot_m * INCHES_PER_METRE,
                }));
                i = j + 1;
                continue;
            }
        }
        i += 1;
    }

    if windows.is_empty() {
        return Err("No clean coast-deceleration intervals found in DRIVE telemetry".into());
    }

    let mut decels: Vec<f64> = windows
        .iter()
        .filter_map(|w| w["decel_mps2"].as_f64())
        .collect();
    decels.sort_by(f64::total_cmp);
    let median_decel_mps2 = decels[decels.len() / 2];
    let mean_decel_mps2 = decels.iter().sum::<f64>() / decels.len() as f64;
    let max_overshoot_in = reversals.iter().copied().fold(0.0_f64, f64::max) * INCHES_PER_METRE;
    let glide_margin_in = (max_overshoot_in * 0.5).clamp(0.35, 2.5);
    let decel_in_s2 = median_decel_mps2 * INCHES_PER_METRE;

    let glide_table: Vec<Value> = [0.25, 0.5, 0.75, 1.0, 1.25, 1.5]
        .into_iter()
        .map(|v| {
            let glide_m = (v * v) / (2.0 * median_decel_mps2);
            json!({
                "speed_mps": v,
                "predicted_glide_in": glide_m * INCHES_PER_METRE,
                "predicted_glide_m": glide_m,
            })
        })
        .collect();

    Ok(json!({
        "intervals_found": windows.len(),
        "mean_coast_decel_mps2": mean_decel_mps2,
        "median_coast_decel_mps2": median_decel_mps2,
        "median_coast_decel_in_s2": decel_in_s2,
        "max_stopping_reversal_in": max_overshoot_in,
        "glide_table": glide_table,
        "recommended_stopping_config": {
            "coast_decel_in_s2": (decel_in_s2 * 10.0).round() / 10.0,
            "glide_margin_in": (glide_margin_in * 100.0).round() / 100.0,
            "brake_override_error_in": ((glide_margin_in + 1.5) * 100.0).round() / 100.0,
            "position_tolerance_in": 0.6,
            "heading_tolerance_deg": 2.0,
            "settle_time_ms": 80,
        },
        "intervals": windows,
        "note": "Fitted from uncommanded/decaying DRIVE velocity segments. Apply recommended_stopping_config in src/control/config.rs to let ozton coast smoothly onto targets instead of pulsing reverse/hold brakes.",
    }))
}

fn measure_reversal(samples: &[DriveSample], idx: usize, forward_sign: f64) -> f64 {
    let stop_pos = samples[idx].pos_m;
    let stop_t = samples[idx].t;
    let mut peak = 0.0_f64;
    for s in samples.iter().skip(idx + 1) {
        if s.t - stop_t > 0.45 {
            break;
        }
        let delta = (s.pos_m - stop_pos) * forward_sign;
        if delta < -0.002 {
            peak = peak.max(-delta);
        }
    }
    peak
}

fn extract_drive_samples(session: &Session) -> Result<Vec<DriveSample>, String> {
    let mut samples: Vec<DriveSample> = session
        .rows
        .iter()
        .filter(|r| r.kind == "DRIVE")
        .filter_map(|r| {
            let t = r.time?;
            let l_pos = r.num("left_m")?;
            let r_pos = r.num("right_m")?;
            let l_v = r.num("left_mps")?;
            let r_v = r.num("right_mps")?;
            if ![t, l_pos, r_pos, l_v, r_v].iter().all(|x| x.is_finite()) {
                return None;
            }
            Some(DriveSample {
                t,
                pos_m: 0.5 * (l_pos + r_pos),
                speed_mps: 0.5 * (l_v + r_v),
            })
        })
        .collect();
    samples.sort_by(|a, b| a.t.total_cmp(&b.t));
    samples.dedup_by(|a, b| (a.t - b.t).abs() < 1e-6);
    if samples.len() < 8 {
        return Err("Need at least 8 DRIVE telemetry samples to fit coast deceleration".into());
    }
    Ok(samples)
}

fn idle_motor_intervals(session: &Session) -> Vec<(f64, f64)> {
    let mut by_time: BTreeMap<i64, Vec<f64>> = BTreeMap::new();
    for row in &session.rows {
        if row.kind == "MOTOR" {
            if let (Some(t), Some(v)) = (
                row.time,
                row.num("applied_v").or_else(|| row.num("measured_v")),
            ) {
                if v.is_finite() {
                    by_time
                        .entry((t * 1000.0).round() as i64)
                        .or_default()
                        .push(v.abs());
                }
            }
        }
    }
    let mut windows = Vec::new();
    let mut start = None;
    let mut prev_t: f64 = 0.0;
    for (t_ms, volts) in by_time {
        let t = t_ms as f64 / 1000.0;
        let idle = !volts.is_empty()
            && volts.iter().copied().sum::<f64>() / volts.len() as f64 <= IDLE_VOLTS_THRESHOLD;
        match (start, idle) {
            (None, true) => start = Some(t),
            (Some(s), false) => {
                windows.push((s, prev_t.max(s)));
                start = None;
            }
            _ => {}
        }
        prev_t = t;
    }
    if let Some(s) = start {
        windows.push((s, prev_t.max(s)));
    }
    windows
}

fn is_idle(windows: &[(f64, f64)], t: f64) -> bool {
    windows.iter().any(|&(a, b)| t >= a - 0.02 && t <= b + 0.02)
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_diagnostics::wire::{self, Value as WireValue};

    use super::*;

    #[test]
    fn recovers_constant_coast_deceleration() {
        let mut bytes = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        let decel = 1.6_f64;
        let v0 = 1.2_f64;
        let mut pos = 0.0_f64;
        let dt = 0.01;
        for step in 0..=80 {
            let t = step as f64 * dt;
            let v = (v0 - decel * t).max(0.0);
            pos += v * dt;
            let fields = [
                ("left_m", WireValue::Number(pos)),
                ("right_m", WireValue::Number(pos)),
                ("left_mps", WireValue::Number(v)),
                ("right_mps", WireValue::Number(v)),
            ];
            wire::encode_typed(
                &mut frame,
                "DRIVE",
                Some(Duration::from_secs_f64(t)),
                fields,
            )
            .expect("encode DRIVE");
            bytes.extend_from_slice(&frame);
        }

        let mut sessions = crate::log::parse(&bytes[..]).expect("parse DRIVE session");
        let report = fit_coast(&sessions.remove(0)).expect("coast fit succeeds");
        let fitted = report["median_coast_decel_mps2"].as_f64().expect("decel");
        assert!((fitted - decel).abs() < 0.08, "fitted {fitted} vs {decel}");
        assert!(report["intervals_found"].as_u64().unwrap_or(0) >= 1);
    }
}
