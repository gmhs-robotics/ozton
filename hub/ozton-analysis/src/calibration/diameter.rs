use super::{error, solve, Data, Run, Sample, MAX_GAP_S};

impl Run {
    pub(super) fn diameter(&self) -> Option<f64> {
        let mut values = self
            .samples("DRIVE", None)
            .filter_map(|r| r.num("wheel_dia_m"));
        let d = values.next()?;
        (d > 0. && values.all(|v| v == d)).then_some(d)
    }
}

fn segments(runs: &[&Run]) -> Vec<Sample<1>> {
    let mut samples = Vec::new();
    for run in runs {
        let (Some(reference), Some(d)) = (&run.camera, run.diameter()) else {
            continue;
        };
        let mut start = None;
        let mut previous = None;
        for row in run.samples("TRACKING_INPUT", None) {
            let (Some(t), Some(l), Some(r)) = (row.time, row.num("left_m"), row.num("right_m"))
            else {
                start = None;
                continue;
            };
            if previous
                .replace(t)
                .is_some_and(|last| t <= last || t - last > MAX_GAP_S)
            {
                start = None;
            }
            let (a, left, right) = *start.get_or_insert((t, l, r));
            let (dl, dr) = (l - left, r - right);
            // Use independent chords of at least two wheel diameters. Restrict
            // curvature to 5 degrees (arc/chord discrepancy below 0.04%).
            if (dl - dr).abs() > 0.05 * (dl + dr).abs() || dl * dr < 0. {
                start = None;
                continue;
            }
            let travel = dl.midpoint(dr);
            if travel.abs() < 2. * d {
                continue;
            }
            start = Some((t, l, r));
            if let Some(forward) = reference.straight_travel(a, t) {
                if forward * travel > 0. {
                    samples.push(([travel / d], forward));
                }
            }
        }
    }
    samples
}

impl Data<'_> {
    pub(super) fn fit_diameter(&self, report: &mut Vec<String>) -> Option<f64> {
        if self.train.iter().all(|r| r.camera.is_none()) {
            report.push(
                "Skipped drive diameter · attach iPhone tracking for independent straight travel."
                    .into(),
            );
            return None;
        }
        let train = segments(&self.train);
        let test = segments(&self.test);
        let (check, scope) = if self.test.is_empty() {
            (&train, "training")
        } else {
            (&test, "held out")
        };
        let baseline = self.sim.first()?.diameter();
        let (Some(fit), Some(d)) = (solve(&train), baseline) else {
            report.push("Drive diameter · need DRIVE logs and four straight intervals with iPhone tracking.".into());
            return None;
        };
        if self
            .sim
            .iter()
            .chain(&self.train)
            .chain(&self.test)
            .any(|r| r.diameter() != Some(d))
        {
            report.push("Drive diameter · all runs must log the same wheel diameter.".into());
            return None;
        }
        if check.len() < 4 {
            report.push(
                "Drive diameter · attach iPhone tracking to the held-out run with straight travel."
                    .into(),
            );
            return None;
        }
        let before = error(check, &[d]);
        let after = error(check, &fit.coefficients);
        report.push(format!(
            "iPhone forward travel · {scope} RMS {:.2} → {:.2} mm · {} fit / {} check",
            before * 1000.,
            after * 1000.,
            fit.n,
            check.len()
        ));
        if after >= before || !after.is_finite() {
            report.push(format!(
                "Skipped drive diameter · no improvement on {scope} travel."
            ));
            return None;
        }
        let [diameter] = fit.coefficients;
        report.push(format!(
            "Effective drive wheel diameter · {:.2} mm",
            diameter * 1000.
        ));
        Some(diameter)
    }
}
