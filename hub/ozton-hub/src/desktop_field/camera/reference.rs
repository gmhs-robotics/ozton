mod ui;

use std::sync::{Arc, Mutex};

use ozton_analysis::log::{Row, Session};

use crate::companion::{Camera, ReferenceTrace, RobotReference};

// At 5 Hz the nearest sample in a healthy trace is within 100 ms. Allow
// cadence jitter without joining across a missed observation.
const MAX_DELTA_S: f64 = 0.15;

pub(in crate::desktop_field) struct ReplayCursor {
    pub key: (u64, usize),
    pub title: String,
    pub session: Arc<Session>,
    pub time: f64,
}

#[derive(Clone, Copy)]
struct Event {
    camera: f64,
    log: f64,
}

struct Alignment {
    start: Event,
    end: Event,
}

impl Alignment {
    fn new(start: Event, end: Event) -> Option<Self> {
        // Picking the same edge twice cannot establish clock scale.
        (end.camera - start.camera >= 1.0 && end.log - start.log >= 1.0)
            .then_some(Self { start, end })
    }

    fn camera_time(&self, log: f64) -> Option<f64> {
        if !(self.start.log..=self.end.log).contains(&log) {
            return None;
        }
        Some(self.start.camera + (log - self.start.log) * self.scale())
    }

    fn scale(&self) -> f64 {
        (self.end.camera - self.start.camera) / (self.end.log - self.start.log)
    }
}

#[derive(Default)]
pub(in crate::desktop_field) struct ReferenceView {
    trace: Option<Arc<Mutex<ReferenceTrace>>>,
    selected_lock: Option<String>,
    selected_replay: Option<(u64, usize)>,
    time: f64,
    start: Option<Event>,
    end: Option<Event>,
}

impl ReferenceView {
    pub fn observe(&mut self, camera: &Camera) {
        if !self
            .trace
            .as_ref()
            .is_some_and(|trace| Arc::ptr_eq(trace, &camera.references))
            && !camera
                .references
                .lock()
                .expect("reference trace lock poisoned")
                .samples
                .is_empty()
        {
            self.trace = Some(camera.references.clone());
            self.selected_lock = None;
        }
    }
}

fn nearest(trace: &ReferenceTrace, time: f64) -> Option<&RobotReference> {
    if !(trace.elapsed(trace.samples.front()?)..=trace.elapsed(trace.samples.back()?))
        .contains(&time)
    {
        return None;
    }
    let right = trace
        .samples
        .partition_point(|sample| trace.elapsed(sample) < time);
    right
        .checked_sub(1)
        .and_then(|left| trace.samples.get(left))
        .into_iter()
        .chain(trace.samples.get(right))
        .min_by(|a, b| {
            (trace.elapsed(a) - time)
                .abs()
                .total_cmp(&(trace.elapsed(b) - time).abs())
        })
        .filter(|sample| (trace.elapsed(sample) - time).abs() <= MAX_DELTA_S)
}

fn coverage(trace: &ReferenceTrace, align: &Alignment) -> f64 {
    let lower = align.start.camera.max(trace.elapsed(&trace.samples[0]));
    let upper = align
        .end
        .camera
        .min(trace.elapsed(&trace.samples[trace.samples.len() - 1]));
    let mut covered = 0.0;
    let mut previous = lower;
    for sample in &trace.samples {
        let time = trace.elapsed(sample);
        let end = (time + MAX_DELTA_S).min(upper);
        let start = (time - MAX_DELTA_S).max(previous);
        if end > start {
            covered += end - start;
            previous = end;
        }
    }
    (covered / (align.end.camera - align.start.camera)).clamp(0.0, 1.0)
}

fn mcl_at(session: &Session, cursor: f64) -> Option<&Row> {
    let pose = session.latest("ROBOT_POSE [source=robot]", cursor)?;
    let time = pose.time?;
    let mode = session.latest("LOCALIZATION", cursor)?;
    (cursor - time <= MAX_DELTA_S
        && pose.timestamp_us == mode.timestamp_us
        && !pose.text("seq").is_empty()
        && pose.text("seq") == mode.text("seq")
        && mode.text("estimator") == "MCL"
        && mode.text("corrections_enabled") == "true")
        .then_some(pose)
}

fn comparison<'a>(
    trace: &'a ReferenceTrace,
    align: &Alignment,
    session: &Session,
    cursor: f64,
) -> Option<([f64; 3], &'a RobotReference, f64)> {
    let pose = mcl_at(session, cursor)?;
    let expected = align.camera_time(pose.time?)?;
    let camera = nearest(trace, expected)?;
    let heading = f64::from(camera.heading_rad) - pose.num("heading_rad")?;
    let delta = [
        f64::from(camera.x_m) - pose.num("x_m")?,
        f64::from(camera.y_m) - pose.num("y_m")?,
        heading.sin().atan2(heading.cos()),
    ];
    delta.iter().all(|value| value.is_finite()).then_some((
        delta,
        camera,
        trace.elapsed(camera) - expected,
    ))
}

#[cfg(test)]
mod tests;
