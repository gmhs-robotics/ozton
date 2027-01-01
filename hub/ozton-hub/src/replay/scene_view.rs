use super::Replay;
use crate::{log::Session, models, render3d::Mat4, scene, sim_events, Form};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SceneView {
    Field,
    Robot,
}

impl SceneView {
    /// Sample gaps affect robot visibility. Keep the scene stable while seeking.
    pub(crate) fn preferred(session: &Session) -> Option<Self> {
        let simulation = session.streams.contains_key(sim_events::TRUTH_POSE_STREAM);
        let simulation_bodies = simulation && session.streams.contains_key(sim_events::BODY_POSES);
        if !simulation_bodies
            && !session.streams.keys().any(|name| {
                ozton_scene::reconstruction::relevant(name)
                    && !name.starts_with("LOCALIZATION_")
                    && name != "TELEMETRY_GAP"
            })
        {
            return None;
        }
        if simulation
            || ozton_scene::poses::field_poses_recorded(session)
            || session.streams.contains_key(ozton_log::mcl::KIND)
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
        let scene = ozton_scene::resolution::Query {
            session,
            latest: live,
            seconds: self.t,
            policy: self.policy,
            model: Some(&robot.reconstruction),
            ..Default::default()
        }
        .resolve();
        robot.draw_resolved(Mat4::IDENTITY, &scene);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::Vec3;

    #[test]
    fn field_view_survives_missing_poses_and_respects_manual_choice() {
        use std::time::Duration;

        use ozton_log::{PoseMethod, RobotPose, Value};

        let mut bytes = Vec::new();
        ozton_log::encode(
            &mut bytes,
            "LOCALIZATION_REGISTER",
            Some(Duration::ZERO),
            [("start_x_m", Value::Number(0.))],
        )
        .unwrap();
        let mut decoder = ozton_log::Decoder::default();
        decoder.push(&bytes);
        for time in [10, 20, 52] {
            bytes.clear();
            RobotPose::new(PoseMethod::Estimated, [1., 0., 0.])
                .encode(&mut bytes, Duration::from_millis(time), [])
                .unwrap();
            decoder.push(&bytes);
        }
        let rows = decoder
            .enumerate()
            .map(|(i, packet)| crate::log::Row::from_packet(&packet, i + 1))
            .collect();
        let session = Session::from_rows(rows, 0);
        let mut replay = Replay::default();
        let default = SceneView::preferred(&session);
        assert!(ozton_scene::poses::estimate_at(&session, 0.020).is_some());
        assert!(ozton_scene::poses::estimate_at(&session, 0.045).is_none());
        assert!(ozton_scene::poses::estimate_at(&session, 0.052).is_some());
        assert_eq!(replay.current_scene(default), SceneView::Field);
        replay.scene_view = Some(SceneView::Robot);
        assert_eq!(replay.current_scene(default), SceneView::Robot);
    }

    #[test]
    fn follow_camera_keeps_its_target_only_until_reset_or_next_pose() {
        let mut replay = Replay::default();
        replay.toggle_robot_follow();
        assert_eq!(replay.field_camera_target(Some(Vec3::X)), Vec3::X);
        assert_eq!(replay.field_camera_target(None), Vec3::X);
        assert_eq!(replay.field_camera_target(Some(Vec3::Y)), Vec3::Y);
        replay.reset_simulation();
        assert_eq!(replay.field_camera_target(None), Vec3::ZERO);
    }
}
