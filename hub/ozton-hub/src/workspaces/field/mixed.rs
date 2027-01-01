//! Input identities survive changes of view, split, and the handoff from capture to review.
mod alignment;
mod capture;
pub(crate) use capture::CaptureStatus;
mod evidence {
    use ozton_scene::resolution::{Missing, Origin};

    use super::{
        alignment::{in_range, micros, pose},
        ClockMap, Tab,
    };
    use crate::Form;

    pub(super) fn inspect(
        ui: &mut Form,
        clock: ClockMap,
        time: Option<i64>,
        other: &Tab,
        primary: &Tab,
        observed: Option<[f64; 3]>,
    ) {
        let history = other.history();
        let aligned = time.and_then(|t| in_range(clock, t, history.as_ref()?));
        let elapsed = micros(aligned.unwrap_or_else(|| other.cursor()));
        let active = history
            .as_ref()
            .and_then(|s| s.input.as_ref())
            .filter(|info| info.clock == Some(clock))
            .and_then(|info| info.clock_at(elapsed))
            .unwrap_or(clock);
        if let Some(t) = active.session_us(elapsed) {
            let offset = i128::from(t) - i128::from(elapsed);
            ui.readout("Clock offset", format!("{:+.3} s", offset as f64 / 1e6));
        }
        let bound = active.uncertainty_us(elapsed);
        ui.readout(
            "Clock uncertainty",
            bound.map_or_else(|| "Unknown".to_string(), |us| format!("±{us} µs")),
        );
        if !primary.compatible(other) || time.is_none() {
            return;
        }
        let (Some(history), Some(t)) = (history, aligned) else {
            ui.weak("No coverage at this time");
            return;
        };
        let (p, evidence) = match pose(&history, t, primary.replay.policy) {
            Ok(sample) => sample,
            Err(Missing::Stale { age_s }) => {
                ui.weak(format!("Stale pose · {age_s:.3} s old"));
                return;
            }
            Err(Missing::Discontinuity) => {
                ui.weak("Gap in pose history");
                return;
            }
            Err(_) => {
                ui.weak("No registered pose at this time");
                return;
            }
        };
        ui.readout("Pose", super::super::tab::pose_label(&evidence));
        let origin = match evidence.origin {
            Origin::Recorded => "Recorded",
            Origin::Interpolated => "Interpolated",
            Origin::Kinematics => "Kinematics",
            Origin::Predicted => "Predicted",
        };
        ui.readout(origin, format!("{:.1} ms old", evidence.age_s * 1000.));
        if let Some(q) = observed {
            let angle = p[2] - q[2];
            ui.readout(
                "Difference",
                format!(
                    "{:.3} m · {:.1}°",
                    (p[0] - q[0]).hypot(p[1] - q[1]),
                    angle.sin().atan2(angle.cos()).to_degrees()
                ),
            );
        }
    }
}

mod inspector;
mod lanes {
    //! Intersect continuous clock segments in session time before projecting onto the view.
    use ozton_analysis::{log::Session, synchronized::ClockSegment};

    use super::{alignment::micros, ClockMap, Workspace};

    struct Span {
        start: i64,
        end: i64,
        clock: ClockMap,
    }

    fn spans(history: Option<&Session>, clock: ClockMap, duration: i64) -> Vec<Span> {
        let segments = history
            .and_then(|s| s.input.as_ref())
            .filter(|info| info.clock == Some(clock))
            .map_or(&[][..], |i| i.segments.as_slice());
        let first = ClockSegment {
            start_elapsed_us: 0,
            clock,
        };
        std::iter::once(&first)
            .chain(segments)
            .enumerate()
            .take_while(|(_, s)| s.start_elapsed_us < duration)
            .filter_map(|(i, s)| {
                let end = segments
                    .get(i)
                    .map_or(duration, |next| next.start_elapsed_us.min(duration));
                Some(Span {
                    start: s.clock.session_us(s.start_elapsed_us)?,
                    end: s.clock.session_us(end)?,
                    clock: s.clock,
                })
            })
            .collect()
    }

    fn intersections(mut base: &[Span], mut other: &[Span], duration: i64) -> Vec<(f32, f32)> {
        let mut ranges = vec![];
        while let (Some(a), Some(b)) = (base.first(), other.first()) {
            let start = a.start.max(b.start);
            let end = a.end.min(b.end);
            if start < end {
                let fraction = |t| (a.clock.elapsed_us(t) / duration as f64).clamp(0., 1.) as f32;
                ranges.push((fraction(start), fraction(end)));
            }
            if a.end <= b.end {
                base = &base[1..];
            }
            if b.end <= a.end {
                other = &other[1..];
            }
        }
        ranges
    }

    impl Workspace {
        pub(in crate::workspaces::field) fn lanes(
            &self,
            id: u64,
            duration: f64,
        ) -> Vec<Vec<(f32, f32)>> {
            let Some(view) = self.tabs.iter().find(|t| t.id == id) else {
                return vec![];
            };
            let base = self.sessions.inputs[&view.input];
            let Some(clock) = base.clock.filter(|_| duration > 0.) else {
                return vec![];
            };
            let duration = micros(duration);
            let primary = spans(view.history().as_deref(), clock, duration);
            self.sessions
                .inputs
                .iter()
                .filter(|(key, i)| **key != view.input && i.session == base.session)
                .filter_map(|(&key, i)| {
                    let history = self.owner_view(key)?.history()?;
                    let other = spans(Some(&history), i.clock?, micros(history.duration));
                    Some(intersections(&primary, &other, duration))
                })
                .collect()
        }
    }

    #[test]
    fn paused_source_has_a_gap_and_paused_view_skips_the_gap() {
        let identity = ClockMap::identity();
        let mut input = ozton_analysis::recording::InputInfo::new("sim", "robot", Some(identity));
        input.segments.push(ClockSegment {
            start_elapsed_us: 250_000,
            clock: super::anchor(250_000, 750_000),
        });
        let history = Session {
            input: Some(input),
            ..Default::default()
        };
        let pauses = spans(Some(&history), identity, 500_000);
        let full = spans(None, identity, 1_000_000);
        assert_eq!(
            intersections(&full, &pauses, 1_000_000),
            [(0., 0.25), (0.75, 1.)]
        );
        assert_eq!(
            intersections(&pauses, &full, 500_000),
            [(0., 0.5), (0.5, 1.)]
        );
    }
}
mod options {
    use super::{alignment::micros, anchor, Sessions, Source, Tab};
    use crate::Form;

    impl Sessions {
        pub(super) fn source_options(&mut self, ui: &mut Form, primary: &Tab, other: &Tab) -> bool {
            let key = other.input;
            let input = self.inputs[&key];
            let base = self.inputs[&primary.input];
            let compatible = primary.compatible(other);
            let toggle = ui.action(
                compatible && input.clock.is_some(),
                false,
                if primary.hidden.contains(&key) {
                    "Show overlay"
                } else {
                    "Hide overlay"
                },
            );
            if self
                .open
                .get(&base.session)
                .is_some_and(|state| state.capture.busy())
                || matches!(primary.source, Source::Replay { .. })
            {
                return toggle;
            }
            let time = base.clock.and_then(|c| primary.session_time(c));
            let alignment = time.map(|t| (other, t)).or_else(|| {
                input
                    .clock
                    .and_then(|c| other.session_time(c))
                    .map(|t| (primary, t))
            });
            if let Some((target, t)) = alignment {
                let ready = [primary, other]
                    .iter()
                    .all(|tab| tab.history().is_some_and(|s| !s.rows.is_empty()));
                if ui.action(ready, false, "Align current cursors") {
                    if let Some(meta) = self.inputs.get_mut(&target.input) {
                        meta.clock = Some(anchor(micros(target.cursor()), t));
                    }
                }
            }
            if let Some(meta) = self.inputs.get_mut(&key) {
                if ui.action(
                    time.is_some() && input.clock.is_some(),
                    false,
                    "Unlink clock",
                ) {
                    meta.clock = None;
                }
            }
            toggle
        }
    }
}
mod reopen {
    //! Opening a mixed OZLOG mounts all producer epochs from the same immutable file.
    use std::{collections::BTreeMap, sync::Arc};

    use super::{Source, Workspace};
    use crate::app::tasks::Loaded;

    impl Workspace {
        pub(in crate::workspaces::field) fn reopen_inputs(&mut self, id: u64, run: Arc<Loaded>) {
            let Some(primary) = self.tab_mut(id).map(|t| t.input) else {
                return;
            };
            let active = self.active;
            let mut entities = BTreeMap::new();
            for (index, history) in run.sessions.iter().enumerate() {
                let Some(info) = &history.input else {
                    continue;
                };
                let input = if index == 0 {
                    primary
                } else {
                    let view = self.mount(
                        Source::Replay {
                            run: run.clone(),
                            index,
                            loader: None,
                        },
                        entities.get(&info.entity).copied(),
                    );
                    let Some(tab) = self.tab_mut(view) else {
                        continue;
                    };
                    tab.data = tab.telemetry().map(super::Data::Telemetry);
                    tab.input
                };
                if let Some(metadata) = self.sessions.inputs.get_mut(&input) {
                    if entities.insert(&info.entity, metadata.session).is_none() {
                        let session = self
                            .sessions
                            .open
                            .get(&metadata.session)
                            .filter(|state| !state.layout_selected);
                        let layout = info
                            .references
                            .get("operator_field")
                            .and_then(|name| crate::sim_events::field_layout(name));
                        if let (Some(session), Some(layout)) = (session, layout) {
                            session.layout.set(layout);
                        }
                    }
                    metadata.clock = info.clock;
                }
            }
            if let Some(active) = active {
                self.focus(active);
            }
        }
    }
}
#[cfg(test)]
mod tests;
mod views;

use std::{collections::BTreeMap, path::Path};

use ozton_analysis::synchronized::{Anchor, ClockMap};

use super::{Data, Source, Tab, Workspace};

#[derive(Clone, Copy)]
struct Input {
    session: u64,
    entity: u64,
    clock: Option<ClockMap>,
}

#[derive(Default)]
pub(super) struct Sessions {
    inputs: BTreeMap<u64, Input>,
    open: BTreeMap<u64, Session>,
    notices: Vec<Result<&'static str, crate::HubError>>,
    next: u64,
}

#[derive(Default)]
struct Session {
    sources: Vec<u64>,
    layout: std::rc::Rc<std::cell::Cell<crate::scene::FieldLayout>>,
    layout_selected: bool,
    estimate: super::estimate::Shared,
    capture: capture::Capture,
    controls: Option<super::competition::Settings>,
    overview: bool,
}

fn anchor(elapsed_us: i64, session_us: i64) -> ClockMap {
    ClockMap {
        first: Anchor {
            elapsed_us,
            session_us,
            uncertainty_us: None,
        },
        second: None,
    }
}

impl Sessions {
    pub(super) fn insert(&mut self, id: u64, session: Option<u64>) {
        let session = session
            .filter(|key| self.open.contains_key(key))
            .unwrap_or_else(|| {
                self.next += 1;
                self.open.insert(
                    self.next,
                    Session {
                        overview: true,
                        ..Default::default()
                    },
                );
                self.next
            });
        if let Some(state) = self.open.get_mut(&session) {
            state.sources.push(id);
        }
        self.inputs.insert(
            id,
            Input {
                session,
                entity: session,
                clock: Some(anchor(0, 0)),
            },
        );
    }

    pub(super) fn configure_new(
        &mut self,
        input: u64,
        layout: crate::scene::FieldLayout,
        estimate: bool,
    ) {
        if let Some(state) = self
            .inputs
            .get(&input)
            .and_then(|input| self.open.get_mut(&input.session))
        {
            state.layout_selected = true;
            state.layout.set(layout);
            state
                .estimate
                .borrow_mut()
                .reset(estimate && layout != crate::scene::FieldLayout::Empty);
        }
    }

    pub(super) fn remove(&mut self, id: u64) {
        if let Some(input) = self.inputs.remove(&id) {
            self.ensure_origin(input.session);
            if let Some(state) = self.open.get_mut(&input.session) {
                state.sources.retain(|&source| source != id);
                if state.sources.is_empty() {
                    if let Some(result) = state.capture.close() {
                        self.notices.push(result);
                    }
                    self.open.remove(&input.session);
                }
            }
        }
    }

    fn ensure_origin(&mut self, session: u64) {
        if !self
            .inputs
            .values()
            .any(|i| i.session == session && i.clock.is_some())
        {
            if let Some(input) = self.inputs.values_mut().find(|i| i.session == session) {
                input.clock = Some(anchor(0, 0));
            }
        }
    }
}

impl Workspace {
    pub(super) fn bind_layout(&mut self, id: u64) {
        let Some(session) = self
            .session_id(id)
            .and_then(|id| self.sessions.open.get(&id))
        else {
            return;
        };
        let layout = session.layout.clone();
        let estimate = session.estimate.clone();
        if let Some(tab) = self.tab_mut(id) {
            tab.replay.layout = layout.clone();
            tab.replay.estimate = estimate;
            tab.source.set_layout(layout.get());
        }
    }

    pub(crate) fn layout_locked(&self, id: u64) -> bool {
        self.busy_session(id)
            || self.tabs.iter().any(|tab| {
                self.session_id(tab.id) == Some(id)
                    && (tab.source.locks_layout() || tab.connected())
            })
    }

    pub(crate) fn set_session_layout(&mut self, id: u64, layout: crate::scene::FieldLayout) {
        if self.layout_locked(id) {
            return;
        }
        if let Some(state) = self.sessions.open.get_mut(&id) {
            state.layout_selected = true;
            let enabled =
                state.estimate.borrow().enabled && layout != crate::scene::FieldLayout::Empty;
            state.estimate.borrow_mut().reset(enabled);
            state.layout.set(layout);
            for tab in &mut self.tabs {
                if state.sources.contains(&tab.input) {
                    tab.source.set_layout(layout);
                }
            }
        }
    }
    pub(crate) fn supplies_field_objects(&self, id: u64) -> bool {
        self.tabs
            .iter()
            .filter(|tab| self.session_id(tab.id) == Some(id))
            .any(|tab| {
                if let Some(Data::Telemetry(data)) = &tab.data {
                    data.sample_viewport(&tab.replay).is_some()
                        || data.scene_session(tab.replay.follow_live).is_some_and(|s| {
                            s.streams.contains_key(crate::sim_events::FIELD_OBJECTS)
                        })
                } else {
                    false
                }
            })
    }

    pub(crate) fn set_estimate(&self, id: u64, enabled: bool) {
        if self.layout_locked(id) {
            return;
        }
        if let Some(state) = self.sessions.open.get(&id) {
            state
                .estimate
                .borrow_mut()
                .reset(enabled && state.layout.get() != crate::scene::FieldLayout::Empty);
        }
    }
    pub(crate) fn session_id(&self, view: u64) -> Option<u64> {
        let tab = self.tabs.iter().find(|tab| tab.id == view)?;
        self.sessions
            .inputs
            .get(&tab.input)
            .map(|input| input.session)
    }

    pub(crate) fn session_views(&self) -> impl Iterator<Item = (u64, &Tab)> {
        self.sessions
            .open
            .iter()
            .filter_map(|(&id, _)| self.primary(id).map(|tab| (id, tab)))
    }

    fn primary(&self, session: u64) -> Option<&Tab> {
        self.sessions
            .open
            .get(&session)?
            .sources
            .iter()
            .filter_map(|&key| self.owner_view(key))
            .min_by_key(|tab| {
                (
                    tab.detached,
                    !tab.source.provider().is_some_and(|p| p.claims.robot),
                )
            })
    }

    pub(crate) fn overview(&self, view: u64) -> bool {
        self.session_id(view)
            .and_then(|id| self.sessions.open.get(&id))
            .is_some_and(|state| state.overview)
    }
    pub(super) fn busy_session(&self, id: u64) -> bool {
        self.sessions
            .open
            .get(&id)
            .is_some_and(|session| session.capture.busy())
    }
    pub(crate) fn show_overview(&mut self, id: u64) {
        if let Some(view) = self.primary(id).map(|tab| tab.id) {
            self.focus(view);
            if let Some(session) = self.sessions.open.get_mut(&id) {
                session.overview = true;
            }
        }
    }
    pub(crate) fn inspect_source(&mut self, id: u64) {
        self.focus(id);
        if let Some(state) = self
            .session_id(id)
            .and_then(|id| self.sessions.open.get_mut(&id))
        {
            state.overview = false;
        }
    }
    pub(crate) fn close_session(&mut self, id: u64) {
        self.finish_capture(id, None);
        let views = self
            .tabs
            .iter()
            .filter(|tab| self.session_id(tab.id) == Some(id))
            .map(|tab| tab.id)
            .collect::<Vec<_>>();
        for view in views {
            self.close(view);
        }
    }
    pub(crate) fn recording_status(&self, view: u64) -> Option<(CaptureStatus, bool, bool)> {
        let session = self.sessions.open.get(&self.session_id(view)?)?;
        let mut ready = false;
        for &key in &session.sources {
            let tab = self.owner_view(key)?;
            if !tab.source.provider()?.claims.recordable {
                return None;
            }
            ready |= tab.feed().is_some();
        }
        let capture = &session.capture;
        Some((
            capture.status(),
            capture.recording(),
            ready && !capture.busy() && (capture.failure.is_none() || capture.path().is_none()),
        ))
    }
    pub(crate) fn capture_path(&self, view: u64) -> Option<&Path> {
        self.sessions
            .open
            .get(&self.session_id(view)?)?
            .capture
            .path()
    }

    pub(crate) fn capture_failure(&self, view: u64) -> Option<&str> {
        self.sessions
            .open
            .get(&self.session_id(view)?)?
            .capture
            .failure
            .as_deref()
    }

    pub(crate) fn capture_state(&self, path: &Path) -> Option<CaptureStatus> {
        self.sessions.open.values().find_map(|session| {
            (session.capture.path() == Some(path)).then(|| session.capture.status())
        })
    }

    pub(crate) fn capture_busy(&self, path: &Path) -> bool {
        self.capture_state(path).is_some_and(CaptureStatus::busy)
    }

    pub(crate) fn toggle_recording(
        &mut self,
        view: u64,
        root: Option<&Path>,
    ) -> Result<(), crate::HubError> {
        let session = self.session_id(view).ok_or("Session closed")?;
        match self.recording_status(view) {
            Some((_, true, _)) => self.pause_capture(session),
            Some((_, false, true)) => {
                self.start_capture(session, root.ok_or("Open a project to record")?)?
            }
            _ => return Err("Recording unavailable".into()),
        }
        Ok(())
    }
    pub(crate) fn live_targets(&self, view: u64) -> Vec<u64> {
        let Some(session) = self
            .session_id(view)
            .and_then(|id| self.sessions.open.get(&id))
        else {
            return Vec::new();
        };
        session
            .sources
            .iter()
            .filter_map(|&input| self.owner_view(input))
            .filter(|tab| tab.source.has_field_control())
            .map(|tab| tab.id)
            .collect()
    }
    pub(super) fn control_settings(
        &mut self,
        view: u64,
    ) -> Option<&mut Option<super::competition::Settings>> {
        let session = self.session_id(view)?;
        Some(&mut self.sessions.open.get_mut(&session)?.controls)
    }
    fn owner_view(&self, key: u64) -> Option<&Tab> {
        self.tabs
            .iter()
            .find(|t| t.input == key && !matches!(t.source, Source::Shared { .. }))
    }

    pub(super) fn update_views(&mut self, dt: f64) {
        for index in 0..self.tabs.len() {
            let tab = &self.tabs[index];
            if !matches!(tab.source, Source::Shared { .. }) {
                continue;
            }
            let Some(owner) = self.owner_view(tab.input) else {
                continue;
            };
            let source = Source::Shared {
                title: owner.title(),
                live: owner.source.streaming(),
            };
            let snapshot = match &owner.data {
                Some(Data::Telemetry(data)) => Some(data.clone()),
                Some(Data::Camera(camera)) => camera.history().map(super::Telemetry::camera),
                None => None,
            };
            let tab = &mut self.tabs[index];
            tab.source = source;
            if let Some(data) = &snapshot {
                if let Some(history) = data.scene_session(tab.replay.follow_live) {
                    tab.replay.advance(history.duration, data.streaming, dt);
                    tab.replay.brain_screen.update(history, tab.replay.t);
                }
            }
            tab.data = snapshot.map(Data::Telemetry);
        }
        self.update_overlays();
    }
}

impl Tab {
    pub(crate) fn inspecting_history(&self) -> bool {
        self.source.streaming() && !self.replay.follow_live
    }
}
