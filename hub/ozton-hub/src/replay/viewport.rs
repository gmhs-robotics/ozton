use super::{Replay, DEFAULT_CAMERA_DISTANCE};
use crate::{log::Session, models, render3d::*, scene};

impl Replay {
    pub fn render(
        &self,
        rect: emath::Rect,
        s: &Session,
        history: Option<&Session>,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
    ) {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        let target = self.field_camera_target(
            scene::estimate_at(s, self.t).map(|p| scene::ground(p.x, p.y, 0.0)),
        );
        if !self.activate_camera(rect, target, 1.0, true) {
            return;
        }
        scene::draw(
            s,
            history,
            cfg,
            scene::Trail::new(self.t, self.gizmos.full_trail, self.gizmos.future),
            self.gizmos(),
            assets,
            robot_model,
            self.field_layout(None),
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_live(
        &self,
        rect: emath::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        pose: Option<[f32; 3]>,
        motion: Option<&ozton_scene::reconstruction::Frame>,
        layout: scene::FieldLayout,
        optical_camera: Option<&dyn Camera>,
    ) {
        if let Some(camera) = optical_camera {
            record_camera(camera, self.effects, Some(self.pan));
            scene::set_camera_scale(camera.eye(), None);
        } else {
            let target = self.field_camera_target(pose.map(|[x, y, _]| scene::ground(x, y, 0.)));
            if !self.activate_camera(rect, target, 1.0, true) {
                return;
            }
        }
        if let Some(assets) = assets {
            scene::draw_field(cfg, assets, layout);
        }
        if let Some(position) = pose {
            scene::draw_live_robot(position, cfg, robot_model, self.gizmos(), motion);
        }
    }

    pub(crate) fn render_start_placement(
        &self,
        rect: emath::Rect,
        geometry: &crate::geometry::Geometry,
        [x, y, h]: [f32; 3],
        layout: scene::FieldLayout,
        state: scene::PlacementState,
    ) {
        if !self.activate_camera(rect, self.pan, 1.0, true) {
            return;
        }
        if let Some(assets) = geometry.assets.as_deref() {
            scene::draw_field(&geometry.cfg, assets, layout);
        }
        scene::draw_start_placement(
            scene::Pose { x, y, h },
            &geometry.cfg,
            geometry.robot(),
            state,
            self.gizmos(),
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_sim(
        &self,
        rect: emath::Rect,
        session: Option<&Session>,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        field_layout: Option<scene::FieldLayout>,
        dynamic_pieces: Option<&[scene::DynamicPiece]>,
        truth_3d: Option<scene::TruthPose3D>,
        estimate: Option<scene::Pose>,
        bodies: Option<&std::collections::BTreeMap<String, ozton_simulator::protocol::BodyPose>>,
        score: Option<&ozton_simulator::ScoreRecord>,
        screen_plane: Option<ozton_simulator::protocol::ScreenPlane>,
        colliding: bool,
    ) -> Option<glam::Mat4> {
        let target = self.field_camera_target(truth_3d.map(|p| scene::ground(p.x, p.y, p.z)));
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return None;
        }
        let camera = self.build_camera(rect, target, 1.0, true);
        self.set_scene_camera(&camera);
        scene::draw_sim(
            session,
            cfg,
            scene::Trail::new(self.t, self.gizmos.full_trail, self.gizmos.future),
            self.gizmos(),
            assets,
            robot_model,
            self.field_layout(field_layout),
            dynamic_pieces,
            truth_3d,
            estimate,
            bodies,
            score,
            colliding,
        );
        if let Some(plane) = screen_plane {
            self.brain_screen.draw(plane);
        }
        Some(camera.matrix())
    }

    pub fn render_setup(
        &self,
        rect: emath::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot: Option<&models::RobotModel>,
        show_field: bool,
        appearance: &crate::workspaces::robot::object::SetupAppearance<'_>,
    ) -> Option<Camera3D> {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return None;
        }
        let camera = if let Some(frame) = appearance.focus.and_then(|f| f.frame) {
            self.robot_camera(rect, frame.center, frame.radius)
        } else if show_field {
            let camera = self.build_camera(rect, self.pan, 1.0, true);
            self.set_scene_camera(&camera);
            if let Some(assets) = assets {
                scene::draw_field(cfg, assets, self.field_layout(None));
            }
            camera
        } else {
            self.draw_robot_stage(rect, cfg, robot)
        };
        scene::draw_setup(cfg, robot, appearance);
        Some(camera)
    }

    pub(super) fn draw_robot_stage(
        &self,
        rect: emath::Rect,
        cfg: &scene::Config,
        robot: Option<&models::RobotModel>,
    ) -> Camera3D {
        let (min, max) = robot.map_or_else(
            || {
                let center = scene::ground(
                    cfg.robot_center_right_m,
                    cfg.robot_center_forward_m,
                    cfg.robot_height_m * 0.5,
                );
                let half = vec3(cfg.robot_width_m, cfg.robot_height_m, cfg.robot_length_m) * 0.5;
                (center - half, center + half)
            },
            models::RobotModel::bounds,
        );
        let camera = self.robot_camera(rect, (min + max) * 0.5, (max - min).length() * 0.5);
        if self.gizmos().grid {
            draw_robot_grid();
        }
        camera
    }

    fn robot_camera(&self, rect: emath::Rect, center: Vec3, radius: f32) -> Camera3D {
        let vertical = super::HALF_FOV;
        let aspect = (rect.width() / rect.height()).max(0.1);

        let horizontal = (vertical.tan() * aspect).atan();
        let distance = radius / vertical.min(horizontal).sin();
        let scale = (distance / super::FIELD_FIT_MARGIN).max(0.1) / DEFAULT_CAMERA_DISTANCE;

        let camera = self.build_camera(rect, center + self.pan * scale, scale, false);
        self.set_scene_camera(&camera);

        camera
    }

    fn set_scene_camera(&self, camera: &Camera3D) {
        scene::set_camera_scale(camera.position, self.orthographic.then_some(camera.fovy));
        set_camera(camera, self.effects);
    }

    pub(crate) fn build_camera(
        &self,
        rect: emath::Rect,
        target: Vec3,
        scale: f32,
        auto_fit_field: bool,
    ) -> Camera3D {
        let aspect = (rect.width() / rect.height()).max(0.1);
        let base_distance = if auto_fit_field && !self.user_adjusted {
            self.fit_field_distance(aspect)
        } else {
            self.distance
        };
        let distance = base_distance * scale;
        let position = if self.top {
            target + vec3(0.0, distance, 0.0)
        } else {
            target
                + vec3(
                    distance * self.pitch.cos() * self.az.sin(),
                    distance * self.pitch.sin(),
                    distance * self.pitch.cos() * self.az.cos(),
                )
        };
        Camera3D {
            position,
            target,
            up: self.axes().1,
            lens_shift: self.lens_shift,
            projection: if self.orthographic {
                Projection::Orthographics
            } else {
                Projection::Perspective
            },
            fovy: if self.orthographic {
                2. * distance * self.half_height_ratio()
            } else {
                2. * self.half_height_ratio().atan()
            },
            z_near: 0.08 * scale.min(1.0),
            z_far: 35.0 * scale.max(1.0),
            aspect: Some(aspect),
        }
    }

    fn activate_camera(
        &self,
        rect: emath::Rect,
        target: Vec3,
        scale: f32,
        auto_fit_field: bool,
    ) -> bool {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return false;
        }
        let camera = self.build_camera(rect, target, scale, auto_fit_field);
        self.set_scene_camera(&camera);
        true
    }
}
