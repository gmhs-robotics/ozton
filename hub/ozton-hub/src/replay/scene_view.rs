use ozton_analysis::mechanism_playback;

use super::Replay;
use crate::{log::Session, models, render3d::Mat4, scene, sim_events, Form};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SceneView {
    Field,
    Robot,
}

impl SceneView {
    pub(crate) fn preferred(session: &Session, time: f64) -> Option<Self> {
        let simulation = session.streams.contains_key(sim_events::TRUTH_POSE_STREAM);
        let simulation_bodies = simulation && session.streams.contains_key(sim_events::BODY_POSES);
        if !simulation_bodies
            && !mechanism_playback::has_joints(session)
            && !session.streams.keys().any(|name| {
                ozton_scene::reconstruction::relevant(name)
                    && !name.starts_with("LOCALIZATION_")
                    && name != "TELEMETRY_GAP"
            })
        {
            return None;
        }
        if simulation
            || ozton_scene::poses::estimate_at(session, time).is_some()
            || session.latest(ozton_log::mcl::KIND, time).is_some()
        {
            Some(Self::Field)
        } else {
            Some(Self::Robot)
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Field => "Field",
            Self::Robot => "Robot",
        }
    }
}

impl Replay {
    pub(crate) fn current_scene(&self, default: Option<SceneView>) -> SceneView {
        default.map_or(SceneView::Field, |view| self.scene_view.unwrap_or(view))
    }

    pub(crate) fn scene_menu(&mut self, ui: &mut Form, default: SceneView) {
        let selected = self.current_scene(Some(default));
        ui.menu(selected.label(), |ui| self.scene_choices(ui, default));
    }

    pub(super) fn scene_choices(&mut self, ui: &mut Form, default: SceneView) {
        let current = self.current_scene(Some(default));
        for view in [SceneView::Field, SceneView::Robot] {
            if ui.action(true, view == current, view.label()) {
                self.scene_view = Some(view);
                if view != current {
                    self.reset_camera();
                }
            }
        }
    }

    pub(crate) fn render_robot(
        &self,
        rect: emath::Rect,
        session: Option<&Session>,
        cfg: &scene::Config,
        robot: &models::RobotModel,
        live: Option<&ozton_simulator::protocol::LiveScene>,
    ) {
        self.draw_robot_stage(rect, cfg, Some(robot));
        if let Some(live) = live {
            let chassis = scene::TruthPose3D::from(live.truth).world_transform();
            robot.draw_sim_in_frame(Mat4::IDENTITY, Some(&live.bodies), chassis.inverse(), None);
            return;
        }
        let Some(session) = session else {
            return;
        };
        let frame = ozton_scene::replay::Frame::at(session, self.t);
        robot.draw_recorded(Mat4::IDENTITY, frame, cfg.clockwise_heading);
    }
}
