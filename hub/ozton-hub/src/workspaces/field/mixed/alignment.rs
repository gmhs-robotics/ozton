use std::sync::Arc;

use ozton_analysis::{log::Session, synchronized::ClockMap};
use ozton_scene::{poses, replay::Frame, simulation::TRUTH_POSE_STREAM};

use super::{Data, Source, Tab, Workspace};

pub(super) fn micros(t: f64) -> i64 {
    (t * 1e6).round() as i64
}

pub(super) fn in_range(clock: ClockMap, time: i64, duration: f64) -> Option<f64> {
    let t = clock.elapsed_us(time);
    (t >= 0. && t <= micros(duration) as f64).then_some((t / 1e6).min(duration))
}

impl Tab {
    pub(super) fn history(&self) -> Option<Arc<Session>> {
        match self.data.as_ref()? {
            Data::Telemetry(t) => t.session.clone(),
            Data::Camera(c) => c.recording_session(),
        }
    }
    pub(super) fn cursor(&self) -> f64 {
        if matches!(self.data, Some(Data::Camera(_))) {
            self.history().map_or(0., |s| s.duration)
        } else {
            self.replay.t
        }
    }
    fn registered_layout(&self) -> Option<crate::scene::FieldLayout> {
        match self.data.as_ref()? {
            Data::Telemetry(t) => t.layout.or(self.replay.layout),
            Data::Camera(_) => self.replay.layout,
        }
    }
    pub(super) fn compatible(&self, other: &Tab) -> bool {
        self.registered_layout()
            .zip(other.registered_layout())
            .is_none_or(|(a, b)| a == b)
    }
    pub(super) fn simulated(&self) -> bool {
        matches!(self.source, Source::Simulation(_))
            || matches!(&self.data,Some(Data::Telemetry(t)) if t.simulator)
    }
}

pub(super) fn pose(session: &Session, t: f64) -> Option<([f64; 3], &'static str)> {
    let frame = Frame::at(session, t);
    let fresh = |key: &str| {
        session
            .latest(key, t)
            .and_then(|r| r.time)
            .is_some_and(|at| t - at <= poses::MAX_AGE_S)
    };
    if fresh(TRUTH_POSE_STREAM) {
        let p = frame.truth()?.pose;
        return Some(([p.x, p.y, p.heading].map(f64::from), "Simulation"));
    }
    for (source, label) in [
        (poses::Source::Camera, "Camera"),
        (poses::Source::Fusion, "Fused"),
    ] {
        if let Some(p) = source.at(session, t) {
            return Some(([p.x, p.y, p.h].map(f64::from), label));
        }
    }
    if !["ROBOT_POSE [source=robot]", "MOTION_STEP", "PATH_TICK"]
        .into_iter()
        .any(fresh)
    {
        return None;
    }
    let p = poses::registered_estimate(session, t)?;
    Some(([p.x, p.y, p.h].map(f64::from), "Estimate"))
}

impl Workspace {
    pub(in crate::workspaces::field) fn lanes(&self, id: u64, duration: f64) -> Vec<(f32, f32)> {
        let Some(view) = self.tabs.iter().find(|t| t.id == id) else {
            return vec![];
        };
        let base = self.sessions.inputs[&view.input];
        let Some(clock) = base.clock.filter(|_| duration > 0.) else {
            return vec![];
        };
        self.sessions
            .inputs
            .iter()
            .filter(|(key, i)| **key != view.input && i.session == base.session)
            .filter_map(|(&key, i)| {
                let other = self.tabs.iter().find(|t| t.input == key)?;
                let history = other.history()?;
                let other_clock = i.clock?;
                let fraction = |t| {
                    Some(
                        (clock.elapsed_us(other_clock.session_us(micros(t))?) / (duration * 1e6))
                            .clamp(0., 1.) as f32,
                    )
                };
                let range = (fraction(0.)?, fraction(history.duration)?);
                (range.0 < range.1).then_some(range)
            })
            .collect()
    }

    pub(super) fn update_overlays(&mut self) {
        let inputs = &self.sessions.inputs;
        let visible = self.visible();
        for index in 0..self.tabs.len() {
            let primary = &self.tabs[index];
            if !primary.detached && !visible.contains(&primary.id) {
                continue;
            }
            let base = inputs[&primary.input];
            let time = base
                .clock
                .and_then(|c| c.session_us(micros(primary.cursor())));
            let mut overlays = Vec::new();
            if let Some(time) = time {
                for (&id, input) in inputs {
                    if id == primary.input
                        || input.session != base.session
                        || primary.hidden.contains(&id)
                    {
                        continue;
                    }
                    let Some(other) = self
                        .tabs
                        .iter()
                        .find(|t| t.input == id && !matches!(t.source, Source::Shared { .. }))
                    else {
                        continue;
                    };
                    if !primary.compatible(other) {
                        continue;
                    }
                    let Some(history) = other.history() else {
                        continue;
                    };
                    let Some(t) = input
                        .clock
                        .and_then(|c| in_range(c, time, history.duration))
                    else {
                        continue;
                    };
                    if let Some((pose, label)) = pose(&history, t) {
                        overlays.push((format!("{label} · {id}"), pose));
                    }
                }
            }
            self.tabs[index].overlays = overlays;
        }
    }
}
