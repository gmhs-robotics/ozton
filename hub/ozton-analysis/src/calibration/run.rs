use std::path::{Path, PathBuf};

use ozton_log::{RobotPose, Source, Value};

use crate::log::{Row, Session};

/// Pairing tolerances for the recorded pose, independent of estimator gates.
pub(super) const MAX_START_M: f64 = 0.075;
pub(super) const MAX_START_RAD: f64 = 5_f64.to_radians();

pub struct Run {
    pub path: PathBuf,
    pub(super) fingerprint: [u8; 32],
    pub simulation: bool,
    pub route: String,
    pub label: String,
    pub alliance: Option<String>,
    pub side: Option<String>,
    pub field_id: Option<&'static str>,
    pub build: [String; 3],
    pub start: RobotPose,
    pub(super) begin: f64,
    pub(super) references: Vec<super::phone::Reference>,
    pub duration: f64,
    pub(super) truth: Vec<(f64, RobotPose)>,
    pub(super) rows: Vec<Row>,
}

impl Run {
    pub fn read(path: &Path) -> Result<Self, String> {
        let (session, digest) = Self::recording(path)?;
        Self::from_session(path, session, digest)
    }

    pub(super) fn from_session(
        path: &Path,
        session: Session,
        fingerprint: [u8; 32],
    ) -> Result<Self, String> {
        use crate::route::{History, RouteEvent};
        let history = History::read(&session.rows);
        let mut runs = history
            .runs
            .iter()
            .filter_map(|run| Some((run, &session.rows[run.start?])));
        let (run, event) = runs
            .next()
            .ok_or("Missing autonomous route start. Enable event logging.")?;
        if runs.next().is_some() {
            return Err("Choose a recording with one autonomous route.".into());
        }
        let simulation = match session.stream_sources.get(&event.stream_id) {
            Some(Some(Source::Simulation)) => true,
            Some(Some(Source::PhysicalHardware)) => false,
            _ => return Err("Missing or ambiguous firmware source.".into()),
        };
        let field_id = recorded_field(&session)?;
        let route = run.description(&session.rows);
        let legacy_placement = route
            .rsplit_once(", alliance=")
            .and_then(|(_, placement)| placement.split_once(", side="));
        let placement = |key, fallback| event.label(key).or(fallback).map(str::to_ascii_lowercase);
        let alliance = placement("alliance", legacy_placement.map(|(alliance, _)| alliance));
        let side = placement("side", legacy_placement.map(|(_, side)| side));
        if run.label.trim().is_empty() {
            return Err("Missing route name.".into());
        }
        let begin = event.time.ok_or("Missing route timestamp")?;
        let stream = event.stream_id;
        let end = run
            .end
            .filter(|_| run.terminal == Some(RouteEvent::Completed))
            .and_then(|i| session.rows[i].time)
            .filter(|&t| t > begin)
            .ok_or("Route did not complete or is missing its completion event.")?;
        let build = session
            .rows
            .iter()
            .find(|r| r.stream_id == stream && r.kind == "BUILD");
        let build = ["application", "commit", "ozton_commit"]
            .map(|k| build.map_or("", |r| r.text(k)).to_owned());
        let mut rows = Vec::new();
        let mut truth = Vec::new();
        let mut estimate = None;
        for mut row in session.rows {
            let Some(t) = row.time.filter(|t| *t >= begin && *t <= end) else {
                continue;
            };
            row.time = Some(t - begin);
            if simulation
                && row.pose_role() == Some("truth")
                && session.stream_sources.get(&row.stream_id) == Some(&Some(Source::Simulation))
            {
                if let Some(pose) = row.robot_pose() {
                    truth.push((t - begin, pose));
                }
            }
            if t - begin <= 0.25
                && row.stream_id == stream
                && row.pose_role() == Some("robot")
                && row.value("registered") == Some(Value::Bool(true))
            {
                estimate = estimate.or_else(|| row.robot_pose());
            }
            if row.stream_id == stream {
                rows.push(row);
            }
        }
        let start = truth
            .first()
            .filter(|(t, _)| *t <= 0.25)
            .map(|&(_, pose)| pose)
            .or(estimate)
            .ok_or("Missing registered pose within 250 ms of route start.")?;
        Ok(Self {
            path: path.to_owned(),
            fingerprint,
            simulation,
            route,
            label: run.label.clone(),
            alliance,
            side,
            field_id,
            build,
            start,
            begin,
            references: Vec::new(),
            duration: end - begin,
            rows,
            truth,
        })
    }

    pub(super) fn compatible(&self, other: &Self) -> Result<(), String> {
        if let (Some(left), Some(right)) = (self.field_id, other.field_id) {
            if left != right {
                return Err(format!(
                    "Choose recordings from the same field ({left} and {right})."
                ));
            }
        }
        if (self.label.as_str(), &self.alliance, &self.side)
            != (other.label.as_str(), &other.alliance, &other.side)
        {
            return Err("Choose the same route, alliance and side.".into());
        }
        for (a, b) in self.build.iter().zip(&other.build) {
            if a != b
                && ![a, b]
                    .iter()
                    .any(|s| s.is_empty() || s.as_str() == "unknown")
            {
                return Err(
                    "The application or firmware revisions differ. Record the same build.".into(),
                );
            }
        }
        let a = self.start;
        let b = other.start;
        let distance = (a.x_m - b.x_m).hypot(a.y_m - b.y_m);
        let angle = wrap(a.heading_rad - b.heading_rad).abs();
        if !distance.is_finite()
            || !angle.is_finite()
            || distance > MAX_START_M
            || angle > MAX_START_RAD
        {
            return Err(format!(
                "Starts differ by {:.0} mm and {:.1}°. Use runs within 75 mm and 5°.",
                distance * 1000.,
                angle.to_degrees()
            ));
        }
        Ok(())
    }

    pub fn samples<'a>(&'a self, kind: &'a str, port: Option<u8>) -> impl Iterator<Item = &'a Row> {
        self.rows.iter().filter(move |r| {
            r.kind == kind && port.is_none_or(|p| r.num("port") == Some(f64::from(p)))
        })
    }
}

fn recorded_field(session: &Session) -> Result<Option<&'static str>, String> {
    let operator = session
        .input
        .as_ref()
        .and_then(|input| input.references.get("operator_field"))
        .map(String::as_str);
    let contexts = session
        .rows
        .iter()
        .filter(|row| row.kind == "STREAM_CONTEXT")
        .map(|row| row.text("field"));
    let mut field = None;
    for name in operator
        .into_iter()
        .chain(contexts)
        .filter(|name| !name.trim().is_empty())
    {
        // Recording metadata may identify a registered layout, never a filesystem path.
        let layout = ozton_simulator::FieldRegistry::builtin(name)
            .ok_or_else(|| format!("Unknown recorded field {name:?}."))?;
        if field.is_some_and(|id| id != layout.id) {
            return Err("Recording contains conflicting field layouts.".into());
        }
        field = Some(layout.id);
    }
    Ok(field)
}

pub(super) fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}
