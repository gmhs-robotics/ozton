use std::sync::Arc;

use ozton_analysis::{log::Session, synchronized::ClockMap};
use ozton_scene::resolution::{Policy, Query};

use super::{Data, Tab, Workspace};

pub(super) fn micros(t: f64) -> i64 {
    (t * 1e6).round() as i64
}

pub(super) fn in_range(clock: ClockMap, time: i64, history: &Session) -> Option<f64> {
    let duration = history.duration;
    let t = match history
        .input
        .as_ref()
        .filter(|info| info.clock == Some(clock))
    {
        Some(info) => info.elapsed_us(time)?,
        None => clock.elapsed_us(time),
    };
    (t >= 0. && t <= micros(duration) as f64).then_some((t / 1e6).min(duration))
}

impl Tab {
    pub(super) fn session_time(&self, clock: ClockMap) -> Option<i64> {
        let t = micros(self.cursor());
        let active = self
            .history()
            .as_ref()
            .and_then(|s| s.input.as_ref())
            .filter(|info| info.clock == Some(clock))
            .and_then(|info| info.clock_at(t));
        active.unwrap_or(clock).session_us(t)
    }

    pub(in crate::workspaces::field) fn history(&self) -> Option<Arc<Session>> {
        match self.data.as_ref()? {
            Data::Telemetry(t) => t.session.clone(),
            Data::Camera(c) => c.history(),
        }
    }
    pub(super) fn cursor(&self) -> f64 {
        if matches!(self.data, Some(Data::Camera(_))) {
            self.history().map_or(0., |s| s.duration)
        } else {
            self.replay.t
        }
    }
    pub(super) fn compatible(&self, other: &Tab) -> bool {
        self.replay.field_layout() == other.replay.field_layout()
    }
}

pub(super) fn pose(
    session: &Session,
    t: f64,
    policy: Policy,
) -> Result<([f64; 3], ozton_scene::resolution::Evidence), ozton_scene::resolution::Missing> {
    let sample = Query {
        session: Some(session),
        seconds: t,
        policy,
        ..Default::default()
    }
    .primary_pose()?;
    let p = sample.value;
    Ok(([p.x, p.y, p.h].map(f64::from), sample.evidence))
}

impl Workspace {
    pub(super) fn update_overlays(&mut self) {
        let inputs = &self.sessions.inputs;
        for tab in &mut self.tabs {
            tab.entity = inputs[&tab.input].entity;
        }
        let visible = self.visible();
        for index in 0..self.tabs.len() {
            let primary = &self.tabs[index];
            if !primary.detached && !visible.contains(&primary.id) {
                continue;
            }
            let base = inputs[&primary.input];
            let time = base.clock.and_then(|c| primary.session_time(c));
            let mut overlays = Vec::new();
            if !self.overview(primary.id) {
                self.tabs[index].overlays.clear();
                continue;
            }
            if let Some(time) = time {
                for (&id, input) in inputs {
                    if id == primary.input
                        || input.session != base.session
                        || primary.hidden.contains(&id)
                    {
                        continue;
                    }
                    let Some(other) = self.owner_view(id) else {
                        continue;
                    };
                    if !primary.compatible(other) {
                        continue;
                    }
                    if primary.replay.follow_live {
                        if let Some(Data::Camera(camera)) = &other.data {
                            if let Some(pose) = camera.current_reference() {
                                overlays.push((
                                    other.title(),
                                    [pose.x_m, pose.y_m, pose.heading_rad].map(f64::from),
                                ));
                            }
                            continue;
                        }
                    }
                    let Some(history) = other.history() else {
                        continue;
                    };
                    let Some(t) = input.clock.and_then(|c| in_range(c, time, &history)) else {
                        continue;
                    };
                    if let Ok((pose, evidence)) = pose(&history, t, primary.replay.policy) {
                        let label = super::super::tab::pose_label(&evidence);
                        overlays.push((format!("{label} · {id}"), pose));
                    }
                }
            }
            self.tabs[index].overlays = overlays;
        }
    }
}
