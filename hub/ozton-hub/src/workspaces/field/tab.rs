use std::{path::Path, sync::Arc};

use serde_json::Value;

use super::camera;
use crate::{
    app::{
        live::Live,
        tasks::{Loaded, StreamingRun},
    },
    companion::{self},
    geometry::Geometry,
    log,
    replay::{Replay, SceneView},
    scene,
    sim::{LiveViewport, Sim},
};

pub(super) fn pose_label(evidence: &ozton_scene::resolution::Evidence) -> &'static str {
    use ozton_scene::poses::Source as PoseSource;
    if evidence.origin == ozton_scene::resolution::Origin::Predicted {
        return "Prediction";
    }
    match evidence.channel {
        ozton_scene::simulation::TRUTH_POSE_STREAM => "Simulation",
        channel if channel == PoseSource::Camera.stream() => "Camera tracking",
        channel if channel == PoseSource::Fusion.stream() => "Combined tracking",
        _ => "Estimate",
    }
}

pub(crate) enum Source {
    Shared {
        title: String,
        live: bool,
    },
    Usb(Live),
    Replay {
        run: Arc<Loaded>,
        index: usize,
        loader: Option<StreamingRun>,
    },
    Simulation(Box<Sim>),
    Camera(camera::CameraView),
}

impl Source {
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Shared { .. } => "view",
            Self::Usb(_) => "usb",
            Self::Replay { .. } => "replay",
            Self::Simulation(_) => "simulation",
            Self::Camera(_) => "camera",
        }
    }
}

impl Tab {
    pub(crate) fn recording_path(&self) -> Option<&Path> {
        match &self.source {
            Source::Shared { .. } => None,
            Source::Replay { run, .. } => Some(&run.path),
            Source::Usb(live) => live.capture_path(),
            Source::Simulation(sim) => sim.capture_path(),
            Source::Camera(view) => match &self.data {
                Some(Data::Camera(camera)) => camera.recording_path(),
                _ => view.path.as_deref(),
            },
        }
    }

    pub(crate) fn can_duplicate(&self) -> bool {
        !self.is_loading()
            && (self.has_route_history() || matches!(self.source, Source::Replay { .. }))
    }

    pub(crate) fn has_route_history(&self) -> bool {
        matches!(&self.data, Some(Data::Telemetry(data)) if data.session.is_some())
    }

    pub(crate) fn display_title(&self) -> String {
        if let Source::Replay { run, index, .. } = &self.source {
            if run.sessions.get(*index).is_none_or(|s| s.input.is_none()) {
                return crate::workspaces::runs::recording_display_name(&run.path, None).0;
            }
        }
        self.title()
    }

    pub(crate) fn title(&self) -> String {
        match &self.source {
            Source::Shared { title, .. } => format!("{title} · View"),
            Source::Usb(live) => live
                .port()
                .map_or("USB".into(), |port| format!("USB · {port}")),
            Source::Replay { run, index, .. } => {
                if let Some(input) = run.sessions.get(*index).and_then(|s| s.input.as_ref()) {
                    let title = input.references.get("title").unwrap_or(&input.id);
                    if input.epoch == 0 {
                        title.clone()
                    } else {
                        format!("{title} · {}", input.epoch)
                    }
                } else {
                    run.path
                        .file_name()
                        .unwrap_or(run.path.as_os_str())
                        .to_string_lossy()
                        .into_owned()
                }
            }
            Source::Simulation(sim) => format!("Simulation {} ({})", self.id, sim.route),
            Source::Camera(view) if !view.publisher.is_empty() => {
                format!("Camera · {}", view.publisher)
            }
            Source::Camera(_) => "Phone camera".into(),
        }
    }
}

pub(crate) struct Tab {
    pub(super) controls: Option<super::competition::Settings>,
    pub id: u64,
    pub(super) input: u64,
    pub(super) entity: u64,
    pub(super) overlays: Vec<(String, [f64; 3])>,
    pub(super) hidden: std::collections::HashSet<u64>,
    pub source: Source,
    pub replay: Replay,
    pub geometry: Geometry,
    pub data: Option<Data>,
    pub(super) pinned: bool,
    pub(crate) detached: bool,
    pub(crate) background: bool,
}

/// Every producer supplies a snapshot for the frame. The 3D renderer, playback and
/// inspectors consume the same telemetry cursor. Video uses the same tab lifecycle.
pub(crate) enum Data {
    Telemetry(Telemetry),
    Camera(Box<companion::Camera>),
}

#[derive(Clone, Default)]
pub(crate) struct Telemetry {
    pub session: Option<Arc<log::Session>>,
    live_scene: Option<Arc<log::Session>>,
    pub viewport: Option<Arc<LiveViewport>>,
    pub report: Option<Arc<Value>>,
    pub streaming: bool,
    pub simulator: bool,
    pub fallback_pose: Option<[f32; 3]>,
    pub layout: Option<scene::FieldLayout>,
}

impl Telemetry {
    pub(super) fn camera(session: Arc<log::Session>) -> Self {
        Self {
            session: Some(session),
            streaming: true,
            ..Default::default()
        }
    }
    pub fn score(&self, replay: &Replay) -> Option<ozton_simulator::ScoreRecord> {
        if !replay.scoring {
            return None;
        }
        self.field_state(replay)
    }

    pub fn field_state(&self, replay: &Replay) -> Option<ozton_simulator::ScoreRecord> {
        if !self.simulator {
            return None;
        }
        let session = self.scene_session(replay.follow_live)?;
        let layout = replay.field_layout(self.layout);
        crate::sim_events::competition_score_at(session, replay.t, Some(layout))
    }

    pub fn sample_viewport(
        &self,
        replay: &Replay,
    ) -> Option<Arc<ozton_simulator::protocol::LiveScene>> {
        if self.streaming && replay.follow_live {
            return self.viewport.as_ref()?.sample();
        }
        None
    }

    pub fn scene_session(&self, follow_live: bool) -> Option<&log::Session> {
        self.scene_snapshot(follow_live).map(Arc::as_ref)
    }
    pub(super) fn scene_snapshot(&self, follow_live: bool) -> Option<&Arc<log::Session>> {
        if let Some(scene) = self.live_scene.as_ref().filter(|scene| {
            follow_live
                && self.streaming
                && self
                    .session
                    .as_ref()
                    .is_none_or(|history| scene.duration >= history.duration)
        }) {
            return Some(scene);
        }
        self.session.as_ref()
    }
}

impl Tab {
    pub(crate) fn overlay_poses(&self) -> &[(String, [f64; 3])] {
        &self.overlays
    }

    pub fn default_view(&self) -> Option<SceneView> {
        let Some(Data::Telemetry(data)) = &self.data else {
            return None;
        };
        SceneView::preferred(data.session.as_deref()?, self.replay.t)
    }

    pub(crate) fn load_progress(&self) -> Option<(u64, u64)> {
        match &self.source {
            Source::Replay {
                loader: Some(stream),
                ..
            } => Some((stream.bytes_read, stream.total_bytes)),
            _ => None,
        }
    }

    // Preview needs the live redraw cadence even when no writer owns this camera.
    pub(crate) fn needs_live_frames(&self) -> bool {
        self.source.streaming()
            || matches!(&self.data, Some(Data::Camera(camera)) if camera.active())
    }

    pub(crate) fn is_loading(&self) -> bool {
        self.load_progress().is_some()
    }

    pub fn telemetry(&self) -> Option<Telemetry> {
        match &self.source {
            Source::Shared { .. } => None,
            Source::Usb(live) => {
                let view = live.view();
                let history = view.as_ref().filter(|v| v.rows != 0);
                Some(Telemetry {
                    session: history.map(|v| Arc::clone(&v.session)),
                    report: history.map(|v| Arc::clone(&v.report)),
                    live_scene: view.and_then(|v| v.live_scene.clone()),
                    streaming: live.active(),
                    fallback_pose: live.pose(),
                    ..Default::default()
                })
            }
            Source::Replay { run, index, .. } => Some(Telemetry {
                simulator: run
                    .sessions
                    .get(*index)
                    .is_some_and(|s| s.streams.contains_key(crate::sim_events::TRUTH_POSE_STREAM)),
                layout: run
                    .sessions
                    .get(*index)
                    .and_then(|s| crate::sim_events::recorded_layout(s)),
                session: run.sessions.get(*index).cloned(),
                report: run.reports.get(*index).cloned(),
                ..Default::default()
            }),
            Source::Simulation(sim) => {
                let view = sim.view();
                let history = view.as_ref().filter(|view| view.rows != 0);
                Some(Telemetry {
                    session: history.map(|v| Arc::clone(&v.session)),
                    report: history.map(|v| Arc::clone(&v.report)),
                    live_scene: view.and_then(|v| v.live_scene.clone()),
                    viewport: sim.live_viewport(),
                    streaming: sim.running(),
                    simulator: true,
                    layout: Some(sim.field_layout()),
                    fallback_pose: Some(sim.start_pose().map(|v| v as f32)),
                })
            }
            Source::Camera(_) => None,
        }
    }

    pub fn select_recording_session(&mut self, index: usize) {
        if let Source::Replay {
            run,
            index: current,
            ..
        } = &mut self.source
        {
            if *current != index && index < run.sessions.len() {
                *current = index;
                self.replay.reset();
                self.replay.follow_live = false;
            }
        }
    }

    pub fn capture_active(&self, path: &Path) -> bool {
        match &self.source {
            Source::Usb(live) => live.active() && live.capture_path() == Some(path),
            Source::Simulation(sim) => sim.capture_path() == Some(path),
            _ => false,
        }
    }
}

impl Source {
    pub fn streaming(&self) -> bool {
        match self {
            Self::Shared { live, .. } => *live,
            Self::Usb(live) => live.active(),
            Self::Simulation(sim) => sim.running(),
            Self::Camera(view) => view.capture.started(),
            Self::Replay { .. } => false,
        }
    }
}

impl Tab {
    pub(super) fn companion_frame(&self, sample_live: bool) -> Option<companion::FieldSnapshot> {
        let data = match (self.data.as_ref()?, &self.source) {
            (Data::Telemetry(data), _) => data,
            (Data::Camera(camera), Source::Camera(view)) => {
                let pose = if view.is_combined() {
                    view.fused_pose
                        .as_ref()
                        .map(|p| [p.x_m, p.y_m, p.heading_rad])
                } else {
                    camera
                        .current_reference()
                        .map(|p| [p.x_m, p.y_m, p.heading_rad])
                };
                return Some(companion::FieldSnapshot {
                    entity: self.entity,
                    policy: self.replay.policy,
                    clockwise: self.geometry.cfg.clockwise_heading,
                    layout: self.replay.field_layout(None),
                    seconds: self.replay.t,
                    duration: 0.,
                    pose,
                    source: Some(if view.is_combined() {
                        "Combined tracking"
                    } else {
                        "Camera tracking"
                    }),
                });
            }
            _ => return None,
        };
        let session = data.scene_session(self.replay.follow_live);
        let seconds = self.replay.t;
        let live = sample_live
            .then(|| data.sample_viewport(&self.replay))
            .flatten();
        let query = ozton_scene::resolution::Query {
            entity: self.entity,
            session,
            latest: live.as_deref(),
            seconds,
            policy: self.replay.policy,
            ..Default::default()
        };
        let seconds = query.time();
        let sample = query
            .primary_pose()
            .ok()
            .map(|sample| {
                let p = sample.value;
                let source = pose_label(&sample.evidence);
                ([p.x, p.y, p.h], source)
            })
            .or_else(|| {
                data.fallback_pose
                    .filter(|_| session.is_none() && live.is_none())
                    .map(|pose| (pose, if data.simulator { "Start" } else { "USB" }))
            });
        let (pose, source) = sample.unzip();
        Some(companion::FieldSnapshot {
            entity: self.entity,
            policy: self.replay.policy,
            clockwise: self.geometry.cfg.clockwise_heading,
            layout: self.replay.field_layout(data.layout),
            seconds,
            duration: session.map_or(0., |s| s.duration),
            pose,
            source,
        })
    }
}
