//! Least-squares calibration and reproducible fit diagnostics.

use std::{error::Error, f64::consts::PI};
use serde::Serialize;
/// Reference measurements come from a tape measure, fixture, or calibrated sensor.
/// Record each experiment under a separate name when fitting different hardware.
pub enum CalibrationSample {
    Straight {
        meters: f64,
        wheel_turns: [f64; 2],
    },
    Turn {
        radians: f64,
        wheel_travel: [f64; 2],
    },
    ForwardOffset {
        radians: f64,
        pod_travel: f64,
    },
    LateralOffset {
        radians: f64,
        pod_travel: f64,
    },
    Range {
        reference: f64,
        measured: f64,
    },
    Voltage {
        speed: f64,
        acceleration: f64,
        volts: f64,
    },
}

impl CalibrationSample {
    pub fn parse(kind: &str, values: [Option<f64>; 3]) -> Result<Option<Self>, InvalidSample> {
        let [a, b, c] = values;
        let required =
            |value: Option<f64>| value.filter(|value| value.is_finite()).ok_or(InvalidSample);
        let sample = match kind {
            "straight" => Self::Straight {
                meters: required(a)?,
                wheel_turns: [required(b)?, required(c)?],
            },
            "turn" => Self::Turn {
                radians: required(a)?,
                wheel_travel: [required(b)?, required(c)?],
            },
            "forward-offset" => Self::ForwardOffset {
                radians: required(a)?,
                pod_travel: required(b)?,
            },
            "lateral-offset" => Self::LateralOffset {
                radians: required(a)?,
                pod_travel: required(b)?,
            },
            "range-calibration" => Self::Range {
                reference: required(a)?,
                measured: required(b)?,
            },
            "voltage" => Self::Voltage {
                speed: required(a)?,
                acceleration: required(b)?,
                volts: required(c)?,
            },
            _ => return Ok(None),
        };
        Ok(Some(sample))
    }

}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidSample;


pub const COLUMNS: &str = "kind               a                       b                       c
straight           reference distance (m)  left wheel turns        right wheel turns
turn               reference heading (rad) left wheel travel (m)   right wheel travel (m)
lateral-offset     reference heading (rad) lateral wheel travel (m)
forward-offset     reference heading (rad) forward wheel travel (m)
range-calibration  reference range (m)     measured range (m)
voltage            measured speed (m/s)    acceleration (m/s²)     applied voltage (V)
Use the name column to isolate a sensor, motor, or trial.";

#[derive(Default)]
pub struct Dataset {
    straight: Vec<[f64; 3]>,
    turn: Vec<[f64; 3]>,
    lateral: Vec<[f64; 3]>,
    forward: Vec<[f64; 3]>,
    range: Vec<[f64; 3]>,
    voltage: Vec<[f64; 3]>,
}

impl Dataset {
    pub fn push_sample(&mut self, sample: CalibrationSample) {
        match sample {
            CalibrationSample::Straight {
                meters,
                wheel_turns: [left, right],
            } => self.straight.push([meters, left, right]),
            CalibrationSample::Turn {
                radians,
                wheel_travel: [left, right],
            } => self.turn.push([radians, left, right]),
            CalibrationSample::ForwardOffset {
                radians,
                pod_travel,
            } => self.forward.push([radians, pod_travel, 0.0]),
            CalibrationSample::LateralOffset {
                radians,
                pod_travel,
            } => self.lateral.push([radians, pod_travel, 0.0]),
            CalibrationSample::Range {
                reference,
                measured,
            } => self.range.push([reference, measured, 0.0]),
            CalibrationSample::Voltage {
                speed,
                acceleration,
                volts,
            } => self.voltage.push([speed, acceleration, volts]),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Estimate {
    pub name: &'static str,
    pub value: f64,
    pub samples: usize,
    pub rmse: f64,
}

pub fn fit(data: &Dataset) -> Result<Vec<Estimate>, Box<dyn Error>> {
    let mut estimates = Vec::new();
    for (rows, name, sample, positive) in [
        (
            &data.straight,
            "LEFT_WHEEL_DIAMETER_M",
            (|[distance, turns, _]| (turns * PI, distance)) as fn([f64; 3]) -> (f64, f64),
            true,
        ),
        (
            &data.straight,
            "RIGHT_WHEEL_DIAMETER_M",
            |[distance, _, turns]| (turns * PI, distance),
            true,
        ),
        (
            &data.turn,
            "TRACK_WIDTH_M",
            |[angle, left, right]| (angle, right - left),
            true,
        ),
        (
            &data.lateral,
            "LATERAL_WHEEL_OFFSET_M",
            |[angle, travel, _]| (-angle, travel),
            false,
        ),
        (
            &data.forward,
            "FORWARD_WHEEL_OFFSET_M",
            |[angle, travel, _]| (angle, travel),
            false,
        ),
    ] {
        if rows.is_empty() {
            continue;
        }
        let (value, rmse) = slope(rows.iter().copied().map(sample))
            .filter(|(value, _)| !positive || *value > 0.0)
            .ok_or_else(|| format!("insufficient or inconsistent samples for {name}"))?;
        estimates.push(Estimate {
            name,
            value,
            samples: rows.len(),
            rmse,
        });
    }
    if !data.range.is_empty() {
        let count = data.range.len();
        if count < 3 || data.range.iter().any(|row| row[0] <= 0.0 || row[1] <= 0.0) {
            return Err("range calibration requires three positive pairs".into());
        }
        let error = |row: &[f64; 3]| row[1] - row[0];
        let mean = data.range.iter().map(error).sum::<f64>() / count as f64;
        let sum_squared = data
            .range
            .iter()
            .map(|row| (error(row) - mean).powi(2))
            .sum::<f64>();
        let sigma = (sum_squared / (count - 1) as f64).sqrt().max(0.001);
        let rmse = (sum_squared / count as f64).sqrt();
        estimates.push(Estimate {
            name: "RANGE_BIAS_M",
            value: mean,
            samples: count,
            rmse,
        });
        estimates.push(Estimate {
            name: "RANGE_SIGMA_M",
            value: sigma,
            samples: count,
            rmse,
        });
    }
    if !data.voltage.is_empty() {
        let (coefficients, samples, rmse) = feedforward(&data.voltage).ok_or(
            "feedforward needs independent acceleration and speed samples in both directions",
        )?;
        for (name, value) in ["KS_VOLTS", "KV_VOLTS_PER_MPS", "KA_VOLTS_PER_MPS2"]
            .into_iter()
            .zip(coefficients)
        {
            estimates.push(Estimate {
                name,
                value,
                samples,
                rmse,
            });
        }
    }
    if estimates.is_empty() {
        return Err("no calibration samples found".into());
    }
    if estimates
        .iter()
        .any(|estimate| !estimate.value.is_finite() || !estimate.rmse.is_finite())
    {
        return Err("calibration values overflowed".into());
    }
    Ok(estimates)
}

fn slope(samples: impl Iterator<Item = (f64, f64)> + Clone) -> Option<(f64, f64)> {
    let (mut cross, mut norm, mut count) = (0.0, 0.0, 0);
    for (x, y) in samples.clone() {
        cross += x * y;
        norm += x * x;
        count += 1;
    }
    if count < 2 || norm <= 1e-9 || !norm.is_finite() {
        return None;
    }
    let value = cross / norm;
    let rmse =
        (samples.map(|(x, y)| (y - value * x).powi(2)).sum::<f64>() / f64::from(count)).sqrt();
    (value.is_finite() && rmse.is_finite()).then_some((value, rmse))
}

/// Solves the column-normalized least-squares system by modified Gram-Schmidt.
fn feedforward(rows: &[[f64; 3]]) -> Option<([f64; 3], usize, f64)> {
    let mut columns = [Vec::new(), Vec::new(), Vec::new()];
    let mut volts = Vec::new();
    for &[speed, acceleration, voltage] in rows {
        if speed.abs() <= 0.01 {
            continue;
        }
        columns[0].push(speed.signum());
        columns[1].push(speed);
        columns[2].push(acceleration);
        volts.push(voltage);
    }
    let count = volts.len();
    if count < 6 || !columns[0].contains(&-1.0) || !columns[0].contains(&1.0) {
        return None;
    }
    let dot = |left: &[f64], right: &[f64]| left.iter().zip(right).map(|(a, b)| a * b).sum::<f64>();
    let scales = columns.each_ref().map(|column| dot(column, column).sqrt());
    if scales
        .iter()
        .any(|scale| !scale.is_finite() || *scale < 1e-9)
    {
        return None;
    }
    for (column, scale) in columns.iter_mut().zip(scales) {
        column.iter_mut().for_each(|value| *value /= scale);
    }
    let mut r = [[0.0; 3]; 3];
    let mut response = [0.0; 3];
    for i in 0..3 {
        r[i][i] = dot(&columns[i], &columns[i]).sqrt();
        if r[i][i] < 1e-4 {
            return None;
        }
        columns[i].iter_mut().for_each(|value| *value /= r[i][i]);
        response[i] = dot(&columns[i], &volts);
        let (basis, remaining) = columns.split_at_mut(i + 1);
        for (offset, column) in remaining.iter_mut().enumerate() {
            let j = i + 1 + offset;
            r[i][j] = dot(&basis[i], column);
            for (value, component) in column.iter_mut().zip(&basis[i]) {
                *value -= r[i][j] * component;
            }
        }
    }
    let mut coefficients = [0.0; 3];
    for i in (0..3).rev() {
        let projection = (i + 1..3).map(|j| r[i][j] * coefficients[j]).sum::<f64>();
        coefficients[i] = (response[i] - projection) / r[i][i];
    }
    for (coefficient, scale) in coefficients.iter_mut().zip(scales) {
        *coefficient /= scale;
        if !coefficient.is_finite() || *coefficient < -1e-8 {
            return None;
        }
        *coefficient = coefficient.max(0.0);
    }
    let [ks, kv, ka] = coefficients;
    let residuals = rows
        .iter()
        .filter(|row| row[0].abs() > 0.01)
        .map(|[speed, acceleration, voltage]| {
            (voltage - (ks * speed.signum() + kv * speed + ka * acceleration)).powi(2)
        })
        .sum::<f64>();
    Some((coefficients, count, (residuals / count as f64).sqrt()))
}
