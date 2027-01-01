use ozton_robot::{calibration::RangeNoise, DeviceKind};

use super::{
    fit::{median, Sample},
    Data, FitContext, Report, Run, MAX_GAP_S,
};

pub(super) fn power(context: &FitContext<'_>, report: &mut Report) {
    let data = context.data;
    let mut lines = Vec::new();
    if let Some([resistance]) = data.compare(
        &battery(&data.sim),
        &battery(&data.train),
        &battery(&data.test),
        "Voltage sag",
        "V",
        &mut lines,
    ) {
        if resistance > 0. {
            report.profile.battery_resistance_ohm = Some(resistance);
            lines.push(format!("Battery and wiring · {:.1} mΩ", resistance * 1000.));
        } else {
            lines.push("Skipped battery resistance · voltage did not fall under load.".into());
        }
    }
    report.sections.push(("Power".into(), lines));
}

pub(super) fn ranges(context: &FitContext<'_>, report: &mut Report) {
    context.devices(
        report,
        |kind| kind == DeviceKind::Distance,
        |device, profile, lines| {
            if let Some(range) = context.data.range(device.port, lines) {
                profile.ranges.insert(device.port, range);
            }
        },
    );
}

pub(super) fn rotation_travel(context: &FitContext<'_>, report: &mut Report) {
    context.devices(
        report,
        |kind| kind == DeviceKind::Rotation,
        |device, _, lines| {
            context.data.rotation(device.port, lines);
        },
    );
}

pub(super) fn gyros(context: &FitContext<'_>, report: &mut Report) {
    let data = context.data;
    let imu_count = context
        .robot
        .devices
        .values()
        .filter(|d| d.kind == DeviceKind::Inertial)
        .count();
    context.devices(
        report,
        |kind| kind == DeviceKind::Inertial,
        |device, profile, lines| {
            let simulated = stationary_rates(&data.sim);
            let real = stationary_rates(&data.train);
            let Some(fitted) = sigma(&real).filter(|_| imu_count == 1 && !simulated.is_empty())
            else {
                lines.push("Need one identifiable IMU and stationary rate samples.".into());
                return;
            };
            lines.push(format!(
                "Stationary gyro σ · {:.3}°/s · {} samples",
                fitted.to_degrees(),
                real.len()
            ));
            if data.noise_improves(
                sigma(&simulated),
                fitted,
                sigma(&stationary_rates(&data.test)),
                lines,
            ) {
                profile.gyro_sigma_rad_s.insert(device.port, fitted);
            }
        },
    );
}

fn stationary_rates(runs: &[&Run]) -> Vec<f64> {
    let mut rates = Vec::new();
    for run in runs {
        let mut previous: Option<(f64, f64, f64)> = None;
        let mut stationary_since = None;
        for row in run.samples("TRACKING_INPUT", None) {
            let (Some(time), Some(left), Some(right)) =
                (row.time, row.num("left_m"), row.num("right_m"))
            else {
                previous = None;
                stationary_since = None;
                continue;
            };
            let last = previous.replace((time, left, right));
            let Some((start, _, _)) = last.filter(|(t, l, r)| {
                time > *t
                    && time - t <= MAX_GAP_S
                    && (left - l).abs() < 1e-6
                    && (right - r).abs() < 1e-6
            }) else {
                stationary_since = None;
                continue;
            };
            if time - *stationary_since.get_or_insert(start) >= 0.1 {
                if let Some(rate) = row.num("raw_yaw_radps").filter(|v| v.is_finite()) {
                    rates.push(rate);
                }
            }
        }
    }
    rates
}

pub(super) fn battery(runs: &[&Run]) -> Vec<Sample<1>> {
    let mut samples = Vec::new();
    for run in runs {
        // Center each run separately to remove its unknown open-circuit voltage.
        let rows: Vec<_> = run
            .samples("BATTERY", None)
            .filter_map(|r| {
                let (v, i) = (r.num("volts")?, r.num("current_a")?);
                (v.is_finite() && v > 0. && i.is_finite() && i >= 0.).then_some((v, i))
            })
            .collect();
        if rows.is_empty() {
            continue;
        }
        let mean_v = rows.iter().map(|r| r.0).sum::<f64>() / rows.len() as f64;
        let mean_i = rows.iter().map(|r| r.1).sum::<f64>() / rows.len() as f64;
        samples.extend(rows.into_iter().map(|(v, i)| ([mean_i - i], v - mean_v)));
    }
    samples
}

pub(super) fn sigma(samples: &[f64]) -> Option<f64> {
    if samples.len() < 8 {
        return None;
    }
    let center = median(samples.to_vec())?;
    let value = median(samples.iter().map(|x| (x - center).abs()).collect())? / 0.67449;
    value.is_finite().then_some(value)
}

fn range_noise(runs: &[&Run], port: u8) -> Option<RangeNoise> {
    let mut differences = Vec::new();
    let mut ranges = Vec::new();
    for run in runs {
        let mut last = None;
        let mut stationary_since = None;
        let mut last_frame = None;
        for r in &run.rows {
            let Some(t) = r.time else { continue };
            if r.kind == "TRACKING_INPUT" {
                let still = r.num("raw_forward_mps").is_some_and(|v| v.abs() < 0.005)
                    && r.num("raw_yaw_radps").is_some_and(|v| v.abs() < 0.01);
                if !still || last_frame.is_none_or(|prev| t - prev > MAX_GAP_S) {
                    stationary_since = None;
                    last = None;
                } else {
                    stationary_since.get_or_insert(t);
                }
                last_frame = Some(t);
            }
            if r.kind != "DISTANCE" || r.num("port") != Some(f64::from(port)) {
                continue;
            }
            let Some(mm) = r.num("raw_mm").filter(|mm| (20.0..=2000.).contains(mm)) else {
                last = None;
                continue;
            };
            if !stationary_since.is_some_and(|start| t - start >= 0.1)
                || last_frame.is_none_or(|prev| t - prev > MAX_GAP_S)
            {
                continue;
            }
            let range = mm / 1000.;
            if let Some((time, d)) = last.replace((t, range)) {
                if t > time && t - time <= MAX_GAP_S {
                    ranges.push(range);
                    differences.push((range - d) / std::f64::consts::SQRT_2);
                }
            }
        }
    }
    Some(RangeNoise {
        sigma_m: sigma(&differences)?,
        reference_m: median(ranges)?,
    })
}

impl Data<'_> {
    // Compare stationary dispersions separately from the motion regressions.
    pub(super) fn noise_improves(
        &self,
        baseline: Option<f64>,
        fitted: f64,
        holdout: Option<f64>,
        report: &mut Vec<String>,
    ) -> bool {
        let Some(baseline) = baseline else {
            report.push("Need stationary simulation samples for comparison.".into());
            return false;
        };
        if fitted <= 0. || fitted == baseline {
            report.push("No distinct, measurable noise fit.".into());
            return false;
        }
        if self.test.is_empty() {
            return true;
        }
        let Some(check) = holdout else {
            report.push("Need more stationary samples on the held-out run.".into());
            return false;
        };
        if (fitted - check).abs() >= (baseline - check).abs() {
            report.push("Stationary noise did not improve on the held-out run.".into());
            return false;
        }
        true
    }

    pub(super) fn range(&self, port: u8, report: &mut Vec<String>) -> Option<RangeNoise> {
        let real = range_noise(&self.train, port);
        let sim = range_noise(&self.sim, port);
        if let Some(real) = real {
            let baseline = sim.map_or("unresolved".into(), |s| {
                format!("{:.2} mm", s.sigma_m * 1000.)
            });
            report.push(format!(
                "Stationary σ · sim {baseline} · real {:.2} mm at {:.2} m",
                real.sigma_m * 1000.,
                real.reference_m
            ));
            if self
                .sim
                .iter()
                .any(|run| run.samples("DISTANCE", Some(port)).next().is_some())
            {
                let normalized = |r: RangeNoise| r.sigma_m / r.reference_m;
                let test = range_noise(&self.test, port);
                return self
                    .noise_improves(
                        sim.map(normalized),
                        normalized(real),
                        test.map(normalized),
                        report,
                    )
                    .then_some(real);
            }
        }
        report.push(
            "Need paired range readings and stationary intervals with resolved noise.".into(),
        );
        None
    }

    pub(super) fn rotation(&self, port: u8, report: &mut Vec<String>) {
        let span = |runs: &[&Run]| {
            median(
                runs.iter()
                    .filter_map(|run| {
                        let mut values = run
                            .samples("ROTATION", Some(port))
                            .filter_map(|r| r.num("raw_position_deg"))
                            .filter(|v| v.is_finite());
                        let first = values.next()?;
                        let (lo, hi) =
                            values.fold((first, first), |(lo, hi), v| (lo.min(v), hi.max(v)));
                        Some(hi - lo)
                    })
                    .collect(),
            )
        };
        if let (Some(a), Some(b)) = (span(&self.sim), span(&self.train)) {
            report.push(format!("Encoder span · sim {a:.1}° · real {b:.1}°. A known shaft reference is required for zero and scale."));
        } else {
            report.push("Missing paired rotation samples.".into());
        }
    }
}
