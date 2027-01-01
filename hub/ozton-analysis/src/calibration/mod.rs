//! Paired autonomous-run identification. Fits consume measured channels only.
mod alignment;
mod comparison;
mod fit {
    //! Robust least squares with column scaling and a rank check. A constant
    //! speed run cannot separate static friction, viscous loss and inertia.
    use nalgebra::{DMatrix, DVector};

    pub type Sample<const N: usize> = ([f64; N], f64);

    pub(super) struct Fit<const N: usize> {
        pub coefficients: [f64; N],
        pub rms: f64,
        pub n: usize,
    }

    pub(super) fn median(mut values: Vec<f64>) -> Option<f64> {
        if values.is_empty() {
            return None;
        }
        values.sort_unstable_by(f64::total_cmp);
        let mid = values.len() / 2;
        Some(values[mid].midpoint(values[(values.len() - 1) / 2]))
    }

    pub(super) fn error<const N: usize>(rows: &[Sample<N>], coefficients: &[f64; N]) -> f64 {
        (rows
            .iter()
            .map(|(x, y)| (dot(x, coefficients) - y).powi(2))
            .sum::<f64>()
            / rows.len() as f64)
            .sqrt()
    }

    fn dot<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
        a.iter().zip(b).map(|(x, y)| x * y).sum()
    }

    pub(super) fn solve<const N: usize>(rows: &[Sample<N>]) -> Option<Fit<N>> {
        let n = rows.len();
        // Require residual degrees of freedom and at least four observations per coefficient.
        if n < 4 * N
            || rows
                .iter()
                .any(|(x, y)| !y.is_finite() || !x.iter().all(|v| v.is_finite()))
        {
            return None;
        }
        let mut weights = vec![1.; n];
        let mut coefficients = [0.; N];
        for _ in 0..8 {
            let matrix = DMatrix::from_fn(n, N, |i, j| rows[i].0[j] * weights[i]);
            let y = DVector::from_fn(n, |i, _| rows[i].1 * weights[i]);
            let solution = solve_scaled(matrix, &y)?;
            coefficients = std::array::from_fn(|i| solution[i]);
            let residuals: Vec<_> = rows
                .iter()
                .map(|(x, y)| (dot(x, &coefficients) - y).abs())
                .collect();
            // Huber cutoff at 95% Gaussian efficiency, scale from median absolute residual.
            let cutoff = 1.345 * median(residuals.clone())? / 0.67449;
            if cutoff < 1e-12 {
                break;
            }
            for (weight, r) in weights.iter_mut().zip(residuals) {
                *weight = (cutoff / r.max(cutoff)).sqrt();
            }
        }
        Some(Fit {
            coefficients,
            rms: error(rows, &coefficients),
            n,
        })
    }

    pub(super) fn solve_scaled(
        mut matrix: DMatrix<f64>,
        target: &DVector<f64>,
    ) -> Option<DVector<f64>> {
        if matrix.ncols() == 0
            || matrix.nrows() < 4 * matrix.ncols()
            || matrix.nrows() != target.len()
        {
            return None;
        }
        let mut scales = Vec::with_capacity(matrix.ncols());
        for mut column in matrix.column_iter_mut() {
            let scale = column.norm();
            if scale <= f64::EPSILON || !scale.is_finite() {
                return None;
            }
            scales.push(scale);
            column.unscale_mut(scale);
        }
        let svd = matrix.svd(true, true);
        // Reject even numerically full-rank fits when noise is amplified >100x.
        if svd.singular_values.min() < svd.singular_values.max() / 100. {
            return None;
        }
        let mut solution = svd.solve(target, f64::EPSILON).ok()?;
        for (value, scale) in solution.iter_mut().zip(scales) {
            *value /= scale;
        }
        solution.iter().all(|x| x.is_finite()).then_some(solution)
    }
}
mod motors;
mod phone {
    //! Pair an independent robot-tag track with a physical run. Only time is fitted.
    //! Spatial registration stays fixed so that localization errors remain visible.
    use std::path::Path;

    use ozton_log::Value;

    use super::{
        alignment::{estimate, residuals},
        Run, MAX_GAP_S,
    };
    use crate::pose_comparison::{Alignment, PoseTrack, Recording};

    pub(super) struct Reference {
        track: PoseTrack,
        start: f64,
        pub summary: String,
    }

    impl Run {
        /// Independent right and forward travel (m) and turn (rad) in the starting frame.
        pub fn observed_motion(&self, start: f64, end: f64) -> Option<[f64; 3]> {
            let mut observations = self.references.iter().filter_map(|reference| {
                reference
                    .track
                    .displacement(reference.start + start, reference.start + end)
            });
            let first = observations.next()?;
            if self.references.len() == 1 {
                return Some(first);
            }
            // Unwrap around one observation so cameras straddling ±π agree on a half turn.
            let mut samples = vec![first];
            samples.extend(
                observations
                    .map(|[x, y, turn]| [x, y, first[2] + super::run::wrap(turn - first[2])]),
            );
            let median = |axis: usize| {
                super::fit::median(samples.iter().map(|sample| sample[axis]).collect())
            };
            Some([median(0)?, median(1)?, super::run::wrap(median(2)?)])
        }
    }

    impl Reference {
        pub fn disagreement(&self, simulation: &Run) -> Option<(f64, f64)> {
            let e = residuals(&simulation.truth, &self.track, self.start)?;
            Some((e.distance, e.angle))
        }

        pub(super) fn align(
            run: &Run,
            robot: &crate::log::Session,
            camera: &crate::log::Session,
            path: &Path,
        ) -> Result<Self, String> {
            let track = PoseTrack::aligned(
                Recording {
                    session: robot,
                    path: &run.path.to_string_lossy(),
                    source: "robot",
                    session_index: 0,
                },
                Recording {
                    session: camera,
                    path: &path.to_string_lossy(),
                    source: "camera",
                    session_index: 0,
                },
                Alignment::ElapsedOrigins {
                    left_s: 0.,
                    right_s: 0.,
                },
                MAX_GAP_S,
            )
            .map_err(|e| e.to_string())?;
            let poses: Vec<_> = run
                .samples("ROBOT_POSE", None)
                .filter_map(|r| {
                    if r.pose_role() != Some("robot")
                        || r.value("registered") != Some(Value::Bool(true))
                    {
                        return None;
                    }
                    Some((r.time?, r.robot_pose()?))
                })
                .collect();
            let start = estimate(&poses, &track)?;
            let basis = "observed route start";
            let check = residuals(&poses, &track, start)
                .ok_or("Phone track needs the same start and at least 80% pose coverage.")?;
            let summary = format!(
                "{} ↔ {} · {basis} {start:.3} s · {} pairs · {:.1} mm RMS · {:.2}° RMS",
                path.file_name().unwrap_or_default().to_string_lossy(),
                run.path.file_name().unwrap_or_default().to_string_lossy(),
                check.count,
                check.distance * 1000.,
                check.angle.to_degrees()
            );
            Ok(Self {
                track,
                start,
                summary,
            })
        }
    }
}
mod proposal;
mod recording;
mod report {
    use ozton_robot::{calibration::Calibration, Device, DeviceKind, Robot};

    use super::{motors, sensors, smart_port, Data};

    pub struct FitContext<'a> {
        pub data: &'a Data<'a>,
        pub robot: &'a Robot,
        /// Project calibration with supported updates from earlier methods applied.
        pub current: &'a Calibration,
    }

    /// A method proposes supported measurements and reports the evidence behind them.
    pub type CalibrationMethod = fn(&FitContext<'_>) -> MethodResult;

    #[derive(Default)]
    pub struct MethodResult {
        /// Partial profile merged into the proposal in registration order.
        pub update: Calibration,
        pub sections: Vec<(String, Vec<String>)>,
    }

    pub const DEFAULT_METHODS: &[CalibrationMethod] = &[
        sensors::power,
        smart_port::links,
        motors::fit,
        sensors::ranges,
        sensors::gyros,
        sensors::rotation_travel,
    ];

    impl FitContext<'_> {
        pub fn devices(
            &self,
            accepts: impl Fn(DeviceKind) -> bool,
            mut fit: impl FnMut(&Device, &mut Calibration, &mut Vec<String>),
        ) -> MethodResult {
            let mut result = MethodResult::default();
            let mut devices: Vec<_> = self.robot.devices.iter().collect();
            devices.sort_by_key(|(_, device)| device.port);
            for (name, device) in devices {
                if !accepts(device.kind) {
                    continue;
                }
                let title = format!("Port {} · {}", device.port, device.display_label(name));
                let mut lines = Vec::new();
                fit(device, &mut result.update, &mut lines);
                if !lines.is_empty() {
                    result.sections.push((title, lines));
                }
            }
            result
        }
    }
}
mod run;
mod sensors;
mod smart_port {
    use ozton_robot::{calibration::LinkFit, DeviceKind};

    use super::{Data, FitContext, MethodResult, Run};

    pub(super) fn links(context: &FitContext<'_>) -> MethodResult {
        context.devices(
            |kind| kind != DeviceKind::Radio,
            |device, profile, lines| {
                if let Some(link) = context.data.smart_port(device.port, device.kind, lines) {
                    profile.smart_ports.insert(device.port, link);
                }
            },
        )
    }

    #[derive(Default)]
    struct Receipts {
        delays: Vec<u32>,
        missing: u64,
        sent: u64,
    }

    impl Receipts {
        fn collect(runs: &[&Run], port: u8) -> Self {
            let mut receipts = Self::default();
            for run in runs {
                // A dropped log row is indistinguishable from packet loss.
                let complete = !run.damaged && run.samples("TELEMETRY_GAP", None).next().is_none();
                let mut previous: Option<u32> = None;
                for row in run.samples("SMART_PORT", Some(port)) {
                    if let Some((sample, delivery)) = row
                        .num("sample_us")
                        .zip(row.num("delivery_us"))
                        .filter(|&(sample, delivery)| sample >= 0. && delivery >= sample)
                    {
                        let delay = ((delivery - sample) / 1000.).round();
                        if delay <= f64::from(u32::MAX) {
                            receipts.delays.push(delay as u32);
                        }
                    }
                    let sequence = row
                        .num("packet_sequence")
                        .filter(|number| {
                            number.fract() == 0. && (0.0..=f64::from(u32::MAX)).contains(number)
                        })
                        .map(|number| number as u32);
                    if let Some((last, next)) = previous
                        .zip(sequence)
                        .filter(|(last, next)| complete && next > last)
                    {
                        let sent = u64::from(next - last);
                        receipts.sent += sent;
                        receipts.missing += sent - 1;
                    }
                    previous = sequence;
                }
            }
            receipts
        }

        fn timing(&self) -> Option<(u32, u32)> {
            if self.delays.len() < 2 {
                return None;
            }
            // The link adds a discrete uniform delay from zero through jitter_ms.
            let minimum = *self.delays.iter().min()?;
            Some((minimum, *self.delays.iter().max()? - minimum))
        }

        fn loss(&self) -> Option<f64> {
            (self.sent > 0).then_some(self.missing as f64 / self.sent as f64)
        }
    }

    impl Data<'_> {
        pub(super) fn smart_port(
            &self,
            port: u8,
            kind: DeviceKind,
            lines: &mut Vec<String>,
        ) -> Option<LinkFit> {
            let train = Receipts::collect(&self.train, port);
            let test = Receipts::collect(&self.test, port);
            let mut fit = LinkFit {
                kind,
                latency_ms: None,
                jitter_ms: None,
                loss_probability: None,
            };
            match (train.timing(), test.timing()) {
                (Some((latency, jitter)), Some((minimum, spread))) => {
                    // Compare both endpoints with the same zero-delay baseline.
                    let difference = latency.abs_diff(minimum) as u64 + (latency + jitter).abs_diff(minimum + spread) as u64;
                    if difference == 0 || difference < u64::from(minimum) * 2 + u64::from(spread) {
                        fit.latency_ms = Some(latency);
                        fit.jitter_ms = Some(jitter);
                        lines.push(format!("Smart Port · {latency} ms latency + 0–{jitter} ms jitter"));
                    } else {
                        lines.push("Skipped latency and jitter · delay range disagrees with holdout.".into());
                    }
                }
                _ => lines.push("Skipped latency and jitter · need paired sample and receipt times on one clock in both runs.".into()),
            }
            match (train.loss(), test.loss()) {
                (Some(loss), Some(held)) if (loss - held).abs() < held || loss == held => {
                    fit.loss_probability = Some(loss);
                    lines.push(format!("Smart Port · {:.2}% loss across {} transmissions", loss * 100., train.sent));
                }
                (Some(_), Some(_)) => lines.push("Skipped packet loss · source sequence gaps disagree with holdout.".into()),
                _ => lines.push("Skipped packet loss · need source counters and gap-free receipt logging in both runs.".into()),
            }
            (fit.latency_ms.is_some() || fit.loss_probability.is_some()).then_some(fit)
        }
    }
}

pub use fit::Sample;
use fit::{error, solve};
use ozton_robot::{calibration::Calibration, Robot};
use ozton_robot_model::RobotCadBundle;
pub use proposal::{Proposal, ValueChange};
pub use recording::{fit_recordings, fit_sessions, fit_sessions_with_methods, SessionFit};
pub use report::{CalibrationMethod, FitContext, MethodResult, DEFAULT_METHODS};
pub use run::Run;

const MAX_GAP_S: f64 = 0.25;

pub struct Dataset {
    runs: Vec<Run>,
    methods: Vec<CalibrationMethod>,
}

impl Default for Dataset {
    fn default() -> Self {
        Self::with_methods(DEFAULT_METHODS)
    }
}

impl Dataset {
    /// Methods see the same validated runs and execute in registration order.
    pub fn with_methods(methods: &[CalibrationMethod]) -> Self {
        Self {
            runs: Vec::new(),
            methods: methods.to_vec(),
        }
    }

    pub fn runs(&self) -> &[Run] {
        &self.runs
    }

    pub fn add(&mut self, run: Run) -> Result<(), String> {
        for previous in &self.runs {
            if previous.path == run.path || previous.fingerprint == run.fingerprint {
                return Err("Recording already included.".into());
            }
            previous.compatible(&run)?;
        }
        self.runs.push(run);
        Ok(())
    }

    pub fn remove(&mut self, index: usize) {
        self.runs.remove(index);
    }

    pub fn counts(&self) -> (usize, usize) {
        let sim = self.runs.iter().filter(|r| r.simulation).count();
        (sim, self.runs.len() - sim)
    }

    pub fn solve(&self, robot: &Robot) -> Result<Report, String> {
        self.solve_with_current(robot, &Calibration::default())
    }

    pub fn solve_project(
        &self,
        root: &std::path::Path,
        current: &Calibration,
    ) -> Result<Report, String> {
        let bundle = RobotCadBundle::load_file(&RobotCadBundle::path_for_project(root), Some(root))
            .map_err(|e| e.to_string())?;
        self.solve_with_current(&bundle.description(), current)
    }

    fn solve_with_current(&self, robot: &Robot, current: &Calibration) -> Result<Report, String> {
        robot.validate_model().map_err(|e| e.to_string())?;
        let (sim, mut train): (Vec<_>, Vec<_>) = self.runs.iter().partition(|r| r.simulation);
        if sim.is_empty() || train.is_empty() {
            return Err("Include a simulation and a physical run.".into());
        }
        let test = if train.len() > 1 {
            train.split_off(train.len() - 1)
        } else {
            Vec::new()
        };
        let data = Data { sim, train, test };
        let mut current = current.clone();
        let mut report = Report {
            profile: Calibration::default(),
            sections: data.comparisons(),
        };
        for method in &self.methods {
            let result = method(&FitContext {
                data: &data,
                robot,
                current: &current,
            });
            result
                .update
                .check_hardware(robot)
                .map_err(|error| error.to_string())?;
            current.merge(&result.update);
            report.profile.merge(&result.update);
            for (title, lines) in result.sections {
                if let Some((_, existing)) = report
                    .sections
                    .iter_mut()
                    .find(|(label, _)| label == &title)
                {
                    existing.extend(lines);
                } else {
                    report.sections.push((title, lines));
                }
            }
        }
        report
            .profile
            .check_hardware(robot)
            .map_err(|e| e.to_string())?;
        Ok(report)
    }
}

#[derive(Default)]
pub struct Report {
    pub profile: Calibration,
    pub sections: Vec<(String, Vec<String>)>,
}

pub struct Data<'a> {
    pub sim: Vec<&'a Run>,
    pub train: Vec<&'a Run>,
    pub test: Vec<&'a Run>,
}

impl Data<'_> {
    pub fn field_id(&self) -> Option<&'static str> {
        self.sim
            .iter()
            .chain(&self.train)
            .chain(&self.test)
            .find_map(|run| run.field_id)
    }

    pub fn compare<const N: usize>(
        &self,
        sim: &[Sample<N>],
        real: &[Sample<N>],
        test: &[Sample<N>],
        name: &str,
        unit: &str,
        report: &mut Vec<String>,
    ) -> Option<[f64; N]> {
        let (Some(baseline), Some(candidate)) = (solve(sim), solve(real)) else {
            report.push(format!(
                "{name} · need more independent samples ({} sim, {} real)",
                sim.len(),
                real.len()
            ));
            return None;
        };
        let (check, scope) = if self.test.is_empty() {
            (real, "training")
        } else {
            (test, "held out")
        };
        if check.len() < 4 * N {
            report.push(format!("{name} · insufficient held-out coverage"));
            return None;
        }
        let before = error(check, &baseline.coefficients);
        let after = if self.test.is_empty() {
            candidate.rms
        } else {
            error(check, &candidate.coefficients)
        };
        report.push(format!(
            "{name} · {scope} RMS {before:.4} → {after:.4} {unit} · {} fit / {} check",
            candidate.n,
            check.len()
        ));
        if !before.is_finite() || !after.is_finite() || after >= before {
            report.push("No improvement over the simulated model.".into());
            return None;
        }
        Some(candidate.coefficients)
    }
}

#[cfg(test)]
mod fixtures;
#[cfg(test)]
mod simulation_test;
#[cfg(test)]
mod tests;
