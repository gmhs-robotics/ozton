//! Host-only tuning; all intervals and channel units are explicit.
use serde_json::{json, Value};

use crate::{
    calibration::{CalibrationSample, Dataset},
    log::Session,
};
fn channel<'a>(s: &'a Session, k: &str) -> Result<&'a [[f64; 2]], String> {
    s.series
        .get(k)
        .map(Vec::as_slice)
        .ok_or_else(|| format!("Unknown channel {k}; run channels"))
}
fn held(data: &[[f64; 2]], t: f64, age: f64) -> Option<f64> {
    let p = data[data.partition_point(|p| p[0] <= t).checked_sub(1)?];
    (t - p[0] <= age).then_some(p[1])
}
fn bounds(s: &Session, start: f64, end: f64) -> Result<(), String> {
    if !start.is_finite()
        || !end.is_finite()
        || start < 0.0
        || end <= start
        || end > s.duration + 1e-6
    {
        return Err("Expected 0 <= start < end <= duration".into());
    }
    Ok(())
}
pub fn error(
    s: &Session,
    target: &str,
    measured: &str,
    start: f64,
    end: f64,
    age: f64,
) -> Result<Value, String> {
    bounds(s, start, end)?;
    if !age.is_finite() || age <= 0.0 {
        return Err("max_age must be positive".into());
    }
    let u = channel(s, target)?;
    let y = channel(s, measured)?;
    let rows: Vec<_> = y
        .iter()
        .filter(|p| p[0] >= start && p[0] <= end)
        .filter_map(|p| Some([p[0], held(u, p[0], age)? - p[1]]))
        .collect();
    if rows.is_empty() {
        return Err("No aligned observations".into());
    }
    let mae = rows.iter().map(|p| p[1].abs()).sum::<f64>() / rows.len() as f64;
    Ok(
        json!({"target":target,"measured":measured,"interval_s":[start,end],"error":crate::analysis::stats(&rows),"mae":mae,"alignment":"Previous target sample; matching units required."}),
    )
}
#[derive(Clone, Copy)]
struct Sample {
    t: f64,
    y0: f64,
    y1: f64,
    u: f64,
}
fn fit(rows: &[Sample]) -> Option<[f64; 3]> {
    if rows.len() < 12 {
        return None;
    }
    let n = rows.len() as f64;
    let my = rows.iter().map(|r| r.y0).sum::<f64>() / n;
    let mu = rows.iter().map(|r| r.u).sum::<f64>() / n;
    let mz = rows.iter().map(|r| r.y1).sum::<f64>() / n;
    let (mut yy, mut uu, mut yu, mut yz, mut uz) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for r in rows {
        let y = r.y0 - my;
        let u = r.u - mu;
        let z = r.y1 - mz;
        yy += y * y;
        uu += u * u;
        yu += y * u;
        yz += y * z;
        uz += u * z;
    }
    let det = yy * uu - yu * yu;
    if yy <= 1e-12 || uu <= 1e-12 || det <= 1e-8 * yy * uu {
        return None;
    }
    let a = (yz * uu - uz * yu) / det;
    let b = (uz * yy - yz * yu) / det;
    let c = mz - a * my - b * mu;
    [a, b, c].iter().all(|v| v.is_finite()).then_some([a, b, c])
}
fn rmse(rows: &[Sample], m: [f64; 3]) -> f64 {
    (rows
        .iter()
        .map(|r| (r.y1 - (m[0] * r.y0 + m[1] * r.u + m[2])).powi(2))
        .sum::<f64>()
        / rows.len() as f64)
        .sqrt()
}
#[allow(clippy::too_many_arguments)]
pub fn response(
    s: &Session,
    input: &str,
    output: &str,
    start: f64,
    end: f64,
    dt: f64,
    max_delay: f64,
    lambda: f64,
) -> Result<Value, String> {
    bounds(s, start, end)?;
    if !dt.is_finite()
        || dt <= 0.0
        || !max_delay.is_finite()
        || max_delay < 0.0
        || !lambda.is_finite()
        || lambda <= 0.0
        || max_delay / dt > 100.0
    {
        return Err("Require positive dt/lambda and <=100 delay steps".into());
    }
    let u = channel(s, input)?;
    let y = channel(s, output)?;
    let delays = (max_delay / dt).floor() as usize;
    let mut base = Vec::new();
    for pair in y.windows(2) {
        let (p, q) = (pair[0], pair[1]);
        if p[0] < start + max_delay || q[0] > end || (q[0] - p[0] - dt).abs() > 0.2 * dt {
            continue;
        }
        let inputs: Option<Vec<_>> = (0..=delays)
            .map(|d| held(u, p[0] - d as f64 * dt, 3.0 * dt))
            .collect();
        if let Some(inputs) = inputs {
            base.push((p, q, inputs));
        }
    }
    if base.len() < 40 {
        return Err(format!(
            "Only {} comparable samples; need >=40. Check dt and input rate.",
            base.len()
        ));
    }
    let split = base.len() * 7 / 10;
    let mut best: Option<(f64, usize, [f64; 3], Vec<Sample>)> = None;
    for d in 0..=delays {
        let rows: Vec<_> = base
            .iter()
            .map(|(p, q, u)| Sample {
                t: q[0],
                y0: p[1],
                y1: q[1],
                u: u[d],
            })
            .collect();
        let Some(m) = fit(&rows[..split]) else {
            continue;
        };
        if !(0.0 < m[0] && m[0] < 1.0) || m[1].abs() < 1e-12 {
            continue;
        }
        let score = rmse(&rows[..split], m);
        if score.is_finite() && best.as_ref().is_none_or(|b| score < b.0) {
            best = Some((score, d, m, rows));
        }
    }
    let Some((train, d, [a, b, c], rows)) = best else {
        return Err(
            "No stable identifiable first-order model; use independently excited input".into(),
        );
    };
    let test = &rows[split..];
    let validation = rmse(test, [a, b, c]);
    let naive =
        (test.iter().map(|r| (r.y1 - r.y0).powi(2)).sum::<f64>() / test.len() as f64).sqrt();
    let tau = -dt / a.ln();
    let gain = b / (1.0 - a);
    let delay = d as f64 * dt;
    let pi = if validation < naive && gain > 0.0 {
        let ti = tau.min(4.0 * (lambda + delay));
        let kp = tau / (gain * (lambda + delay));
        json!({"kp":kp,"ki":kp/ti,"kd":0.0,"integral_time_s":ti,"lambda_s":lambda,"status":"candidate_only"})
    } else {
        Value::Null
    };
    Ok(
        json!({"input":input,"output":output,"interval_s":[start,end],"dt_s":dt,"training_samples":split,"validation_samples":test.len(),"validation_start_s":test[0].t,"a":a,"b":b,"intercept":c,"gain":gain,"time_constant_s":tau,"delay_s":delay,"train_rmse":train,"validation_rmse":validation,"persistence_baseline_rmse":naive,"pi_candidate":pi,"method":"First-order ARX, delay selected on training data, chronological 30% one-step holdout; SIMC PI for positive gain if holdout beats persistence.","limitations":["One-step validation is not closed-loop stability validation.","Feedback, saturation, collisions and insufficient excitation can bias fits. Select clean physical response trials.","Candidate gains use continuous-time parallel PI; verify controller units and convention before applying."]}),
    )
}
pub fn feedforward(
    s: &Session,
    speed: &str,
    accel: &str,
    volts: &str,
    start: f64,
    end: f64,
    age: f64,
) -> Result<Value, String> {
    bounds(s, start, end)?;
    if !age.is_finite() || age <= 0.0 {
        return Err("max_age must be positive".into());
    }
    let a = channel(s, accel)?;
    let v = channel(s, volts)?;
    let y = channel(s, speed)?;
    let mut data = Dataset::default();
    let mut n = 0;
    for p in y.iter().filter(|p| p[0] >= start && p[0] <= end) {
        if let (Some(acceleration), Some(voltage)) = (held(a, p[0], age), held(v, p[0], age)) {
            data.push_sample(CalibrationSample::Voltage {
                speed: p[1],
                acceleration,
                volts: voltage,
            });
            n += 1;
        }
    }
    let estimates = crate::calibration::fit(&data).map_err(|e| e.to_string())?;
    Ok(
        json!({"interval_s":[start,end],"aligned_samples":n,"estimates":estimates,"warning":"Requires measured m/s, m/s² and applied volts in both directions. Validate on separate trials."}),
    )
}
pub fn step(
    s: &Session,
    output: &str,
    start: f64,
    end: f64,
    initial: f64,
    target: f64,
    band: f64,
) -> Result<Value, String> {
    bounds(s, start, end)?;
    if ![initial, target, band].iter().all(|v| v.is_finite())
        || target == initial
        || band <= 0.0
        || band >= 1.0
    {
        return Err("Invalid step or tolerance fraction".into());
    }
    let p: Vec<_> = channel(s, output)?
        .iter()
        .filter(|p| p[0] >= start && p[0] <= end)
        .map(|p| [p[0], (p[1] - initial) / (target - initial)])
        .collect();
    if p.len() < 3 {
        return Err("Insufficient samples".into());
    }
    let first = |f: f64| p.iter().find(|p| p[1] >= f).map(|p| p[0] - start);
    let peak = p.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let settle = p
        .iter()
        .rposition(|p| (p[1] - 1.0).abs() > band)
        .map_or(Some(p[0][0] - start), |i| {
            p.get(i + 1).map(|p| p[0] - start)
        });
    Ok(
        json!({"output":output,"samples":p.len(),"interval_s":[start,end],"initial":initial,"target":target,"t10_s":first(0.1),"t90_s":first(0.9),"rise_10_90_s":first(0.9).zip(first(0.1)).map(|(b,a)|b-a),"overshoot_percent":100.0*(peak-1.0).max(0.0),"settle_observed_s":settle,"settle_observed_through_s":p.last().map(|p|p[0]-start),"warning":"Settling only through last observed sample; no interpolation or gap filling."}),
    )
}
