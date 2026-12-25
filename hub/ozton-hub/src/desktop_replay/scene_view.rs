use ozton_analysis::mechanism_playback;

use super::Replay;
use crate::{log::Session, models, render3d::Mat4, scene, sim_events, Form};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SceneView {
    Field,
    Robot,
}

impl SceneView {
    pub(crate) fn preferred(session: &Session, streaming: bool) -> Option<Self> {
        let simulation = session.streams.contains_key(sim_events::SIM_POSE_STREAM);
        let simulation_bodies =
            simulation && session.streams.contains_key(sim_events::KIND_SIM_BODIES);
        if !simulation_bodies && !mechanism_playback::has_joints(session) {
            return None;
        }
        if streaming || simulation || session.streams.contains_key("LOCALIZATION_REGISTER") {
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
        live: Option<&ozton_sim_core::protocol::LiveScene>,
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
        if let Some((pose, bodies)) = frame.robot_relative() {
            let chassis = pose.world_transform();
            robot.draw_sim_in_frame(Mat4::IDENTITY, Some(&bodies), chassis.inverse(), None);
            return;
        }
        robot.draw_recorded(Mat4::IDENTITY, frame.joints());
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_log::{self as wire, JointPosition, JointSource, JointUnit, Value, FILE_HEADER};

    use super::*;

    fn session(joints: bool, registration: bool, simulation: bool) -> Session {
        let mut bytes = FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        let time = Duration::from_millis(20);
        let kind = if registration {
            "LOCALIZATION_REGISTER"
        } else {
            "BUILD"
        };
        wire::encode(&mut frame, kind, Some(time), [("x_m", Value::Number(0.0))]).unwrap();
        bytes.extend_from_slice(&frame);
        if joints {
            JointPosition {
                source: if simulation {
                    JointSource::Simulation
                } else {
                    JointSource::Robot
                },
                name: "lift",
                unit: JointUnit::Metres,
                position: 0.2,
                velocity: None,
            }
            .encode(&mut frame, time)
            .unwrap();
            bytes.extend_from_slice(&frame);
        }
        if simulation {
            wire::RobotPose::new(wire::PoseMethod::Truth, [0.0; 3])
                .encode(&mut frame, time, [])
                .unwrap();
            bytes.extend_from_slice(&frame);
        }
        crate::log::parse(bytes.as_slice()).unwrap().remove(0)
    }

    #[test]
    fn mechanism_replay_opens_without_field_registration() {
        let lift_only = session(true, false, false);
        assert_eq!(
            SceneView::preferred(&lift_only, false),
            Some(SceneView::Robot)
        );
        assert_eq!(
            SceneView::preferred(&lift_only, true),
            Some(SceneView::Field)
        );
        let registered = session(true, true, false);
        assert_eq!(
            SceneView::preferred(&registered, false),
            Some(SceneView::Field)
        );
        let simulation = session(true, false, true);
        assert_eq!(
            SceneView::preferred(&simulation, false),
            Some(SceneView::Field)
        );
        assert!(SceneView::preferred(&session(false, true, false), false).is_none());
    }

    #[test]
    fn scene_override_applies_only_when_robot_view_is_available() {
        let replay = Replay {
            scene_view: Some(SceneView::Robot),
            ..Replay::default()
        };
        assert_eq!(
            replay.current_scene(Some(SceneView::Field)),
            SceneView::Robot
        );
        assert_eq!(replay.current_scene(None), SceneView::Field);
    }
}
