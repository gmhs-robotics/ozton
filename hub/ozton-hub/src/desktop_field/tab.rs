use std::{path::Path, sync::Arc};

use eframe::egui as eg;
use serde_json::Value;

use super::camera;
use crate::{
    companion::{self, STALE_AFTER},
    desktop_geometry::Geometry,
    desktop_live::Live,
    desktop_replay::{Replay, SceneView},
    desktop_sim::Sim,
    desktop_tasks::Loaded,
    log, scene,
};

pub(crate) enum Source {
    Usb(Live),
    Replay { run: Arc<Loaded>, index: usize },
    Simulation(Box<Sim>),
    Camera(camera::CameraView),
}

impl Source {
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Usb(_) => "usb",
            Self::Replay { .. } => "replay",
            Self::Simulation(_) => "simulation",
            Self::Camera(_) => "camera",
        }
    }
}

impl Tab {
    pub(crate) fn title(&self) -> String {
        match &self.source {
            Source::Usb(live) => live
                .port()
                .map_or("USB".into(), |port| format!("USB · {port}")),
            Source::Replay { run, .. } => run
                .path
                .file_name()
                .unwrap_or(run.path.as_os_str())
                .to_string_lossy()
                .into_owned(),
            Source::Simulation(sim) => format!("Simulation {} · {}", self.id, sim.route),
            Source::Camera(view) => format!("Camera · {}", view.publisher),
        }
    }
}

pub(crate) struct Tab {
    pub id: u64,
    pub source: Source,
    pub replay: Replay,
    pub geometry: Geometry,
    pub viewport: Option<eg::Rect>,
    pub data: Option<Data>,
    pub(super) pinned: bool,
    pub(super) closing: bool,
    pub(crate) detached: bool,
}

/// Every producer supplies a snapshot for the frame. The 3D renderer, playback and
/// inspectors consume the same telemetry cursor. Video uses the same tab lifecycle.
pub(crate) enum Data {
    Telemetry(Telemetry),
    Camera(Box<companion::Camera>),
}

#[derive(Default)]
pub(crate) struct Telemetry {
    pub session: Option<Arc<log::Session>>,
    pub report: Option<Arc<Value>>,
    pub streaming: bool,
    pub fallback_pose: Option<[f32; 3]>,
    pub layout: Option<scene::FieldLayout>,
}

impl Tab {
    pub(super) fn viewport_controls(&mut self, ui: &mut eg::Ui, rect: eg::Rect) {
        let height = (ui.spacing().interact_size.y + 4.0).min(rect.height());
        let (controls, _) = rect.split_top_bottom_at_y(rect.top() + height);
        let mut controls_ui = ui.new_child(
            eg::UiBuilder::new()
                .id_salt(("viewport-controls", self.id))
                .max_rect(controls.shrink2(eg::vec2(4.0, 2.0)))
                .layout(eg::Layout::right_to_left(eg::Align::Center)),
        );
        controls_ui.set_clip_rect(ui.clip_rect().intersect(controls));
        let hint = match &self.source {
            Source::Camera(view) => view.reset_hint(),
            _ => "Restore the default viewing angle",
        };
        let reset = controls_ui
            .button("Reset view")
            .on_hover_text(hint)
            .clicked();
        match &mut self.source {
            Source::Camera(view) => {
                if reset {
                    view.reset_view(&mut self.replay);
                }
                if let Some(Data::Camera(camera)) = &self.data {
                    if camera
                        .frame
                        .as_ref()
                        .is_some_and(|frame| frame.received.elapsed() < STALE_AFTER)
                    {
                        view.controls(&mut controls_ui);
                    }
                }
            }
            _ if reset => self.replay.reset_camera(),
            _ => {}
        }
    }

    pub fn default_view(&self) -> Option<SceneView> {
        let Some(Data::Telemetry(data)) = &self.data else {
            return None;
        };
        SceneView::preferred(data.session.as_deref()?, data.streaming)
    }

    pub fn telemetry(&self) -> Option<Telemetry> {
        match &self.source {
            Source::Usb(live) => {
                let view = live.view().filter(|view| view.rows != 0);
                Some(Telemetry {
                    session: view.as_ref().map(|v| Arc::clone(&v.session)),
                    report: view.map(|v| Arc::clone(&v.report)),
                    streaming: live.active(),
                    fallback_pose: live.pose(),
                    ..Default::default()
                })
            }
            Source::Replay { run, index } => Some(Telemetry {
                layout: run
                    .sessions
                    .get(*index)
                    .and_then(|s| crate::sim_events::recorded_layout(s)),
                session: run.sessions.get(*index).cloned(),
                report: run.reports.get(*index).cloned(),
                ..Default::default()
            }),
            Source::Simulation(sim) => {
                #[cfg(unix)]
                let (session, report) =
                    sim.view()
                        .filter(|view| view.rows != 0)
                        .map_or((None, None), |view| {
                            (
                                Some(Arc::clone(&view.session)),
                                Some(Arc::clone(&view.report)),
                            )
                        });
                #[cfg(not(unix))]
                let (session, report) = (None, None);
                Some(Telemetry {
                    session,
                    report,
                    streaming: sim.running(),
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
            Source::Simulation(sim) => sim.running() && sim.capture_path() == Some(path),
            _ => false,
        }
    }
}
