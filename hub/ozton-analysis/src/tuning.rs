//! Observed tracking and step-response metrics; all intervals and channel units are explicit.
use serde_json::{json, Value};

use crate::log::Session;
fn channel<'a>(s: &'a Session, k: &str) -> Result<&'a [[f64; 2]], crate::AnalysisError> {
    Ok(s.series
        .get(k)
        .map(Vec::as_slice)
        .ok_or_else(|| format!("Unknown channel {k}; run channels"))?)
}
fn held(data: &[[f64; 2]], t: f64, age: f64) -> Option<f64> {
    let p = data[data.partition_point(|p| p[0] <= t).checked_sub(1)?];
    (t - p[0] <= age).then_some(p[1])
}
fn bounds(s: &Session, start: f64, end: f64) -> Result<(), crate::AnalysisError> {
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
) -> Result<Value, crate::AnalysisError> {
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
pub fn step(
    s: &Session,
    output: &str,
    start: f64,
    end: f64,
    initial: f64,
    target: f64,
    band: f64,
) -> Result<Value, crate::AnalysisError> {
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
