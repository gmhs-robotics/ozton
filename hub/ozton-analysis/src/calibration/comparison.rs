use std::collections::BTreeSet;

use ozton_log::{RobotPose, Value};

use super::{fit::median, run::wrap, Data, Run, MAX_GAP_S};

struct Trajectory(Vec<(f64, [f64; 3])>);

impl Trajectory {
    fn registered(run: &Run) -> Self {
        let mut points = run
            .samples("ROBOT_POSE", None)
            .filter_map(|r| {
                if r.pose_role() != Some("robot")
                    || r.value("registered") != Some(Value::Bool(true))
                {
                    return None;
                }
                Some((r.time?, r.robot_pose()?))
            })
            .peekable();
        let Some(&(_, start)) = points.peek() else {
            return Self(Vec::new());
        };
        Self(points.map(|(t, p)| (t, relative(p, start))).collect())
    }

    fn at(&self, time: f64) -> Option<[f64; 3]> {
        let next = self.0.partition_point(|v| v.0 < time);
        let &(end, b) = self.0.get(next)?;
        if end == time {
            return Some(b);
        }
        let &(start, a) = self.0.get(next.checked_sub(1)?)?;
        if end - start > MAX_GAP_S {
            return None;
        }
        let f = (time - start) / (end - start);
        Some([
            a[0] + f * (b[0] - a[0]),
            a[1] + f * (b[1] - a[1]),
            a[2] + f * wrap(b[2] - a[2]),
        ])
    }

    fn rms(&self, other: &Self) -> Option<(f64, f64)> {
        let (mut d, mut h, mut count) = (0., 0., 0);
        for &(time, [x, y, yaw]) in &self.0 {
            let Some([a, b, heading]) = other.at(time) else {
                continue;
            };
            d += (x - a).powi(2) + (y - b).powi(2);
            h += wrap(yaw - heading).powi(2);
            count += 1;
        }
        if count < 2 {
            return None;
        }
        Some(((d / f64::from(count)).sqrt(), (h / f64::from(count)).sqrt()))
    }
}

fn relative(p: RobotPose, origin: RobotPose) -> [f64; 3] {
    let (s, c) = origin.heading_rad.sin_cos();
    let (x, y) = (p.x_m - origin.x_m, p.y_m - origin.y_m);
    [
        c * x + s * y,
        c * y - s * x,
        wrap(p.heading_rad - origin.heading_rad),
    ]
}

impl Data<'_> {
    pub(super) fn comparisons(&self) -> Vec<(String, Vec<String>)> {
        let mut sections = Vec::new();
        let mut physical = Vec::new();
        for run in self.train.iter().chain(&self.test) {
            let errors = run.references.iter().flat_map(|camera| {
                self.sim
                    .iter()
                    .filter(|sim| run.same_trajectory(sim))
                    .filter_map(move |sim| camera.disagreement(sim))
            });
            let (d, h) = errors.unzip();
            if let (Some(pos), Some(yaw)) = (median(d), median(h)) {
                physical.push(format!(
                    "{} · {:.1} mm RMS · {:.2}° RMS",
                    run.path.file_name().unwrap_or_default().to_string_lossy(),
                    pos * 1000.,
                    yaw.to_degrees()
                ));
            }
        }
        if !physical.is_empty() {
            sections.push((
                "Simulation truth vs iPhone · field coordinates".into(),
                physical,
            ));
        }
        let phone: Vec<_> = self
            .train
            .iter()
            .chain(&self.test)
            .flat_map(|r| r.references.iter().map(|c| c.summary.clone()))
            .collect();
        if !phone.is_empty() {
            sections.push((
                "iPhone robot tag · localization error and turn reference".into(),
                phone,
            ));
        }
        let mut paths = Vec::new();
        let reference: Vec<_> = self.sim.iter().map(|r| Trajectory::registered(r)).collect();
        for run in self.train.iter().chain(&self.test) {
            let real = Trajectory::registered(run);
            let (distances, angles) = self
                .sim
                .iter()
                .zip(&reference)
                .filter(|(sim, _)| run.same_trajectory(sim))
                .filter_map(|(_, s)| real.rms(s))
                .unzip();
            if let (Some(d), Some(h)) = (median(distances), median(angles)) {
                let name = run.path.file_name().unwrap_or_default().to_string_lossy();
                paths.push(format!(
                    "{name} · {:.1} mm RMS · {:.2}° RMS",
                    d * 1000.,
                    h.to_degrees()
                ));
            }
        }
        if !paths.is_empty() {
            paths.push("Registered estimates relative to each start. Physical accuracy needs an independent reference.".into());
            sections.push(("Sim and real trajectory disagreement".into(), paths));
        }
        let mut tracking = Vec::new();
        for (key, name, scale, unit) in [
            ("cross_m", "Cross-track", 1000., "mm"),
            (
                "heading_error_rad",
                "Heading",
                180. / std::f64::consts::PI,
                "°",
            ),
        ] {
            let rms = |runs: &[&Run]| {
                median(
                    runs.iter()
                        .filter_map(|r| {
                            let (sum, count) = r
                                .samples("PATH_TICK", None)
                                .filter_map(|v| v.num(key))
                                .filter(|v| v.is_finite())
                                .fold((0., 0), |(sum, n), v| (sum + v * v, n + 1));
                            (count > 0).then(|| scale * (sum / f64::from(count)).sqrt())
                        })
                        .collect(),
                )
            };
            if let (Some(a), Some(b)) = (rms(&self.sim), rms(&self.train)) {
                tracking.push(format!(
                    "{name} RMS · sim {a:.2} {unit} · real {b:.2} {unit}"
                ));
            }
        }
        if !tracking.is_empty() {
            sections.push(("Path feedback".into(), tracking));
        }
        let mut joints = Vec::new();
        let keys: BTreeSet<_> = self
            .train
            .iter()
            .flat_map(|r| r.samples("JOINT_POSITION", None))
            .map(|r| (r.text("name"), r.text("unit")))
            .collect();
        for (name, unit) in keys {
            let span = |runs: &[&Run]| {
                median(
                    runs.iter()
                        .filter_map(|r| {
                            let mut values = r
                                .samples("JOINT_POSITION", None)
                                .filter(|j| {
                                    j.text("name") == name
                                        && j.text("unit") == unit
                                        && j.text("source") == "robot"
                                })
                                .filter_map(|j| j.num("position"))
                                .filter(|v| v.is_finite());
                            let first = values.next()?;
                            let (low, high) =
                                values.fold((first, first), |(lo, hi), v| (lo.min(v), hi.max(v)));
                            Some(high - low)
                        })
                        .collect(),
                )
            };
            if let (Some(a), Some(b)) = (span(&self.sim), span(&self.train)) {
                joints.push(format!("{name} · sim {a:.4} {unit} · real {b:.4} {unit}"));
            }
        }
        if !joints.is_empty() {
            sections.push(("Mechanism travel".into(), joints));
        }
        sections
    }
}

pub(super) fn session_errors(runs: &[Run]) -> Vec<String> {
    let trajectories: Vec<_> = runs.iter().map(Trajectory::registered).collect();
    let mut lines = Vec::new();
    for (i, (run, left)) in runs.iter().zip(&trajectories).enumerate() {
        for (other, right) in runs.iter().zip(&trajectories).skip(i + 1) {
            if !run.same_trajectory(other) {
                continue;
            }
            if let Some((position, heading)) = left.rms(right) {
                lines.push(format!(
                    "{} ↔ {} · route offset {:+.3} s · {:.1} mm RMS · {:.2}° RMS",
                    run.path.file_name().unwrap_or_default().to_string_lossy(),
                    other.path.file_name().unwrap_or_default().to_string_lossy(),
                    other.begin - run.begin,
                    position * 1000.,
                    heading.to_degrees()
                ));
            }
        }
    }
    lines
}
