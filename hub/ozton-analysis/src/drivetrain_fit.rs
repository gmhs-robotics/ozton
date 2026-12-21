//! Paired drivetrain load and open-loop pulse calibration.
use std::collections::BTreeMap;

use ozton_robot::{DeviceKind, Robot};
use serde_json::{json, Value};

use crate::{
    calibration::{self, CalibrationSample, Dataset},
    log::Session,
};
fn mean(v: impl Iterator<Item = f64>) -> f64 {
    let (mut sum, mut n) = (0.0, 0);
    for x in v {
        sum += x;
        n += 1;
    }
    sum / n as f64
}
pub fn load(s: &Session, r: &Robot, start: f64, end: f64) -> Result<Value, String> {
    r.validate().map_err(|e| e.to_string())?;
    if !start.is_finite()
        || !end.is_finite()
        || start < 0.0
        || end <= start
        || end > s.duration + 1e-6
    {
        return Err("Select a clean session interval".into());
    }
    let ratio = 36.0 / 48.0;
    let wheel_diameter_m = 3.25 * 0.0254;
    let is_drive_side = |name: &str, side: &str| {
        let lower = name.to_ascii_lowercase();
        lower.contains(side)
            && !lower.contains("intake")
            && !lower.contains("lift")
            && !lower.contains("pivot")
    };
    let collect_side = |side: &str| -> Vec<(u8, f64)> {
        r.devices
            .iter()
            .filter(|(k, d)| d.kind == DeviceKind::Motor && is_drive_side(k, side))
            .map(|(_, d)| (d.port, ratio))
            .collect()
    };
    let groups = [collect_side("left"), collect_side("right")];
    if groups[0].is_empty() || groups[1].is_empty() {
        return Err("Could not infer left/right drive motors from robot.yaml".into());
    }
    let wheel = wheel_diameter_m * std::f64::consts::PI / 60.0;
    let mut frames = BTreeMap::new();
    for row in &s.rows {
        if row.kind == "MOTOR" {
            if let (Some(t), Some(p)) = (row.num("t_ms"), row.num("port")) {
                frames
                    .entry(t as i64)
                    .or_insert_with(BTreeMap::new)
                    .insert(p as u8, row);
            }
        }
    }
    let mut data = Vec::new();
    for (t, frame) in frames {
        let mut values = [[0.0; 4]; 2];
        let mut active = true;
        let mut valid = true;
        for (i, ports) in groups.iter().enumerate() {
            for &(p, g) in ports {
                let Some(row) = frame.get(&p) else {
                    valid = false;
                    break;
                };
                let Some([rpm, request, torque, volts, current]) = (|| {
                    Some([
                        row.num("rpm")?,
                        row.num("request_rpm")?,
                        row.num("torque_nm")?,
                        row.num("measured_v")?,
                        row.num("current_a")?,
                    ])
                })() else {
                    valid = false;
                    break;
                };
                if ![rpm, request, torque, volts, current]
                    .iter()
                    .all(|x| x.is_finite())
                {
                    valid = false;
                    break;
                }
                values[i][0] += rpm * g * wheel / ports.len() as f64;
                values[i][1] += request * g * wheel / ports.len() as f64;
                values[i][2] += torque / g;
                values[i][3] += volts * current;
                active &= (row.num("sdk_mode") == Some(5.0) || row.text("sdk_mode") == "5")
                    && row.text("brake_mode") == "sdk_0";
            }
        }
        if valid {
            data.push(((t as f64 - s.origin) / 1000.0, values, active));
        }
    }
    let velocity = |v: [[f64; 4]; 2]| (v[0][0] + v[1][0]) * 0.5;
    let mut rows = vec![];
    for win in data.windows(3) {
        let [(a, av, _), (t, v, active), (b, bv, _)] = [win[0], win[1], win[2]];
        let (l, r) = (v[0], v[1]);
        let dt1 = t - a;
        let dt2 = b - t;
        if !active
            || t < start
            || t >= end
            || dt1 <= 0.0
            || dt2 <= 0.0
            || dt1 >= 0.25
            || dt2 >= 0.25
        {
            continue;
        }
        let accel = (dt2 * (velocity(v) - velocity(av)) / dt1
            + dt1 * (velocity(bv) - velocity(v)) / dt2)
            / (dt1 + dt2);
        if velocity(v) > 0.25
            && (l[1] + r[1]) * 0.5 > 0.20
            && (r[1] - l[1]).abs() < 0.05
            && (r[0] - l[0]).abs() < 0.10
            && accel.abs() < 0.6
        {
            rows.push((t, v));
        }
    }
    if rows.len() < 10 {
        return Err("Too few comparable forward samples (need 10 complete active frames)".into());
    }
    let side = |i: usize| json!({"torque_nm":mean(rows.iter().map(|(_,v)|v[i][2])),"power_w":mean(rows.iter().map(|(_,v)|v[i][3])),"speed_mps":mean(rows.iter().map(|(_,v)|v[i][0])),"velocity_error_mps":mean(rows.iter().map(|(_,v)|v[i][0]-v[i][1]))});
    let mut blocks = BTreeMap::<i64, Vec<f64>>::new();
    for (t, v) in &rows {
        blocks
            .entry((t / 5.0).floor() as i64)
            .or_default()
            .push(v[1][2] - v[0][2]);
    }
    Ok(
        json!({"interval_s":[start,end],"frames":rows.len(),"left":side(0),"right":side(1),"right_minus_left_torque_nm":mean(rows.iter().map(|(_,v)|v[1][2]-v[0][2])),"right_minus_left_velocity_error_mps":mean(rows.iter().map(|(_,v)|(v[1][0]-v[1][1])-(v[0][0]-v[0][1]))),"block_torque_differences_nm":blocks.values().map(|v|mean(v.iter().copied())).collect::<Vec<_>>(),"note":"Effective closed-loop load only. Current RON gearing must match the recorded firmware. Never use load ratio as a velocity multiplier."}),
    )
}
#[derive(Clone, Copy)]
struct Pulse {
    start: f64,
    stop: f64,
    end: f64,
    volts: f64,
    mode: usize,
}
fn interp(data: &[(f64, [f64; 4])], t: f64) -> Option<[f64; 4]> {
    let i = data.partition_point(|p| p.0 < t);
    let b = data.get(i)?;
    if (b.0 - t).abs() < 1e-9 {
        return Some(b.1);
    }
    let a = data.get(i.checked_sub(1)?)?;
    let dt = b.0 - a.0;
    if dt <= 0.0 || dt > 0.1 {
        return None;
    }
    Some(std::array::from_fn(|j| {
        a.1[j] + (b.1[j] - a.1[j]) * (t - a.0) / dt
    }))
}
fn fit(rows: impl Iterator<Item = [f64; 3]>) -> Option<[f64; 3]> {
    let mut d = Dataset::default();
    for [speed, acceleration, volts] in rows {
        d.push_sample(CalibrationSample::Voltage {
            speed,
            acceleration,
            volts,
        });
    }
    let e = calibration::fit(&d).ok()?;
    if e.len() != 3 {
        return None;
    }
    Some([e[0].value, e[1].value, e[2].value])
}
pub fn pulses(s: &Session) -> Result<Value, String> {
    let mut events: Vec<_> = s
        .rows
        .iter()
        .filter(|r| r.kind == "CALIBRATION_PULSE")
        .filter_map(|r| Some((r.time?, r)))
        .collect();
    events.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut data: Vec<_> = s
        .rows
        .iter()
        .filter(|r| r.kind == "DRIVE")
        .filter_map(|r| {
            Some((
                r.time?,
                [
                    r.num("left_m")?,
                    r.num("right_m")?,
                    r.num("left_mps")?,
                    r.num("right_mps")?,
                ],
            ))
        })
        .filter(|p| p.1.iter().all(|x| x.is_finite()))
        .collect();
    data.sort_by(|a, b| a.0.total_cmp(&b.0));
    data.dedup_by(|a, b| a.0 == b.0);
    if data.len() < 10 {
        return Err("Not enough DRIVE feedback".into());
    }
    let mut pulses = vec![];
    let mut modes = vec![];
    for (i, win) in events.windows(2).enumerate() {
        let [(start, a), (stop, b)] = [win[0], win[1]];
        if a.text("phase") != "drive" || b.text("phase") != "stop" {
            continue;
        }
        let Some(volts) = a.num("volts") else {
            continue;
        };
        if !volts.is_finite() || volts == 0.0 || stop <= start {
            continue;
        }
        let end = events
            .get(i + 2)
            .map_or(stop + 0.45, |v| v.0)
            .min(stop + 0.35);
        if end <= stop {
            continue;
        }
        modes.push(a.text("stop").to_owned());
        pulses.push(Pulse {
            start,
            stop,
            end,
            volts,
            mode: modes.len() - 1,
        });
    }
    if pulses.len() < 4 {
        return Err("Need at least four complete drive/stop pulses".into());
    }
    let reports:Vec<_>=pulses.iter().filter_map(|p|{
        let before=interp(&data,p.stop)?;let after=interp(&data,p.end)?;
        let peak=[2,3].map(|j|data.iter().filter(|v|v.0>=p.start&&v.0<=p.stop).map(|v|v.1[j].abs()).fold(0.0,f64::max));
        Some(json!({"volts":p.volts,"stop":modes[p.mode],"peak_mps":peak,"stop_initial_mps":[before[2],before[3]],"stop_final_mps":[after[2],after[3]],"stop_distance_m":[after[0]-before[0],after[1]-before[1]]}))
    }).collect();
    let side = |i: usize| {
        let mut best = None::<(f64, Value)>;
        for delay in (0..=150).step_by(10) {
            let mut groups = vec![];
            for p in &pulses {
                let mut rows = vec![];
                let mut t = p.start + delay as f64 / 1000.0;
                while t + 0.05 <= p.stop - 0.005 {
                    let vals: Option<Vec<_>> = (0..=5)
                        .map(|k| interp(&data, t + k as f64 * 0.01).map(|v| v[i + 2]))
                        .collect();
                    if let Some(v) = vals {
                        if v.iter().all(|x| x * p.volts.signum() >= 0.025) {
                            let speed =
                                (v[0] * 0.5 + v[1..5].iter().sum::<f64>() + v[5] * 0.5) / 5.0;
                            rows.push([speed, (v[5] - v[0]) / 0.05, p.volts]);
                        }
                    }
                    t += 0.05;
                }
                if !rows.is_empty() {
                    groups.push(rows);
                }
            }
            if groups.len() < 4 {
                continue;
            }
            let mut errors = vec![];
            let mut valid = true;
            for (j, test) in groups.iter().enumerate() {
                let Some([ks, kv, ka]) = fit(groups
                    .iter()
                    .enumerate()
                    .filter(|(k, _)| *k != j)
                    .flat_map(|(_, g)| g.iter().copied()))
                else {
                    valid = false;
                    break;
                };
                errors.extend(
                    test.iter()
                        .map(|[v, a, u]| (ks * v.signum() + kv * v + ka * a - u).powi(2)),
                );
            }
            if !valid || errors.is_empty() {
                continue;
            }
            let Some([ks, kv, ka]) = fit(groups.iter().flatten().copied()) else {
                continue;
            };
            let rmse = mean(errors.into_iter()).sqrt();
            if best.as_ref().is_none_or(|b| rmse < b.0) {
                best = Some((
                    rmse,
                    json!({"delay_ms":delay,"kS_v":ks,"kV_v_per_mps":kv,"kA_v_per_mps2":ka,"heldout_rmse_v":rmse,"pulse_groups":groups.len()}),
                ));
            }
        }
        best.map(|v| v.1)
    };
    Ok(
        json!({"pulses":reports,"left_feedforward":side(0),"right_feedforward":side(1),"note":"50 ms integrated voltage regression, whole-pulse holdout, independent sides; both directions required. Coast/brake distances measured separately. Validate on another run."}),
    )
}
