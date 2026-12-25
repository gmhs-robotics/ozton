use super::{Replay, DEFAULT_CAMERA_DISTANCE};
use crate::{log::Session, models, render3d::*, scene};

impl Replay {
    pub fn render(
        &self,
        rect: emath::Rect,
        s: &Session,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
    ) {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        let target = if self.follow {
            scene::estimate_at(s, self.t).map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, 0.0))
        } else {
            Vec3::ZERO
        } + self.pan;
        if !self.activate_camera(rect, target, 1.0, true) {
            return;
        }
        scene::draw(
            s,
            cfg,
            scene::Trail::new(self.t, self.full_trail, self.future),
            scene::Overlays {
                layers: &self.layers,
                ranges: self.ranges,
                reference: self.reference,
            },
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
        layout: scene::FieldLayout,
        optical_camera: Option<&dyn Camera>,
    ) {
        if let Some(camera) = optical_camera {
            record_camera(camera, self.effects, Some(self.pan));
            scene::set_camera_scale(camera.eye(), None);
        } else if !self.activate_camera(rect, self.pan, 1.0, true) {
            return;
        }
        if let Some(assets) = assets {
            scene::draw_field(cfg, assets, layout);
        }
        if let Some(position) = pose {
            scene::draw_live_robot(position, cfg, robot_model);
        }
    }

    pub(crate) fn render_start_placement(
        &self,
        rect: emath::Rect,
        geometry: &crate::desktop_geometry::Geometry,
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
        bodies: Option<&std::collections::BTreeMap<String, ozton_sim_core::protocol::BodyPose>>,
        score: Option<&ozton_sim_core::ScoreBreakdown>,
        screen_plane: Option<ozton_sim_core::protocol::ScreenPlane>,
        colliding: bool,
    ) -> Option<glam::Mat4> {
        let target = if self.follow {
            truth_3d.map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, p.z))
        } else {
            Vec3::ZERO
        } + self.pan;
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return None;
        }
        let camera = self.build_camera(rect, target, 1.0, true);
        self.set_scene_camera(&camera);
        scene::draw_sim(
            session,
            cfg,
            scene::Trail::new(self.t, self.full_trail, self.future),
            &self.layers,
            self.ranges,
            self.reference,
            assets,
            robot_model,
            self.field_layout(field_layout),
            dynamic_pieces,
            truth_3d,
            estimate,
            bodies,
            score,
            self.scoring,
            screen_plane.is_some(),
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
        highlight_occurrence: Option<&[String]>,
    ) -> Option<Camera3D> {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return None;
        }
        let camera = if show_field {
            let camera = self.build_camera(rect, self.pan, 1.0, true);
            self.set_scene_camera(&camera);
            if let Some(assets) = assets {
                scene::draw_field(cfg, assets, self.field_layout(None));
            }
            camera
        } else {
            self.draw_robot_stage(rect, cfg, robot)
        };
        scene::draw_setup(cfg, robot, highlight_occurrence);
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
        let vertical = super::HALF_FOV;
        let aspect = (rect.width() / rect.height()).max(0.1);
        let radius = (max - min).length() * 0.5;
        let horizontal = (vertical.tan() * aspect).atan();
        let distance = radius / vertical.min(horizontal).sin();
        let scale = (distance / super::FIELD_FIT_MARGIN).max(0.1) / DEFAULT_CAMERA_DISTANCE;
        let center = (min + max) * 0.5;
        let camera = self.build_camera(rect, center + self.pan * scale, scale, false);
        self.set_scene_camera(&camera);
        draw_robot_grid();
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

fn draw_robot_grid() {
    draw_floor_grid(0.95, 0.10, 0.50, -0.0005);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::desktop_replay::{FIELD_HALF_M, FIELD_WALL_TOP_M};

    fn assert_field_fits(replay: &Replay, width: f32, height: f32, label: &str) {
        let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(width, height));
        let cam = replay.build_camera(rect, Vec3::ZERO, 1.0, true);
        let vp = cam.matrix();
        for sx in [-FIELD_HALF_M, FIELD_HALF_M] {
            for sy in [0.0, FIELD_WALL_TOP_M] {
                for sz in [-FIELD_HALF_M, FIELD_HALF_M] {
                    let clip = vp * vec4(sx, sy, sz, 1.0);
                    assert!(clip.w > 0.0, "{label}: corner behind camera");
                    let ndc_x = (clip.x / clip.w).abs();
                    let ndc_y = (clip.y / clip.w).abs();
                    assert!(
                        ndc_x <= 0.87 && ndc_y <= 0.87,
                        "{label}: field clipped at ({sx},{sy},{sz}) -> ndc=({ndc_x:.3},{ndc_y:.3})"
                    );
                }
            }
        }
    }

    #[test]
    fn default_and_reset_camera_fit_complete_field_across_aspects_and_preserve_user_control() {
        let mut replay = Replay::default();
        for (w, h, label) in [
            (912.0, 750.0, "1440x900 center pane"),
            (450.0, 750.0, "narrow split-right pane"),
            (912.0, 360.0, "short split-below pane"),
            (360.0, 780.0, "portrait narrow pane"),
        ] {
            assert_field_fits(&replay, w, h, label);
        }

        // Top-down orthographic view also fits across aspects.
        replay.top = true;
        replay.orthographic = true;
        for (w, h, label) in [
            (912.0, 750.0, "top 1440x900"),
            (450.0, 750.0, "top split-right"),
            (912.0, 360.0, "top split-below"),
        ] {
            assert_field_fits(&replay, w, h, label);
        }

        // Once user adjusts camera, resizing does not overwrite their chosen distance.
        replay.top = false;
        replay.user_adjusted = true;
        replay.distance = 3.2;
        let cam_narrow = replay.build_camera(
            emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(400.0, 800.0)),
            Vec3::ZERO,
            1.0,
            true,
        );
        assert!((cam_narrow.position.length() - 3.2).abs() < 1e-4);

        // Reset camera restores aspect-aware auto-fit.
        replay.reset_camera();
        assert!(!replay.user_adjusted);
        assert_field_fits(&replay, 450.0, 750.0, "after reset in narrow split");
    }
}

#[test]
fn lens_zoom_keeps_eye_and_pointer_fixed_for_both_projections() {
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(900., 600.));
    for orthographic in [false, true] {
        let mut replay = Replay {
            orthographic,
            ..Default::default()
        };
        let before = replay.build_camera(rect, replay.pan, 1., true);
        let pointer = emath::vec2(120., 60.);
        let anchor = vec3(
            2. * pointer.x / rect.width(),
            -2. * pointer.y / rect.height(),
            0.,
        );
        let point = before.matrix().inverse().project_point3(anchor);
        replay.zoom(pointer, rect, 1., true);
        let after = replay.build_camera(rect, replay.pan, 1., true);
        assert!(before.position.abs_diff_eq(after.position, 1e-5));
        assert!(after.fovy < before.fovy);
        assert!(after
            .matrix()
            .project_point3(point)
            .abs_diff_eq(anchor, 0.0001));
        replay.zoom(pointer, rect, -1., true);
        assert!(replay
            .build_camera(rect, replay.pan, 1., true)
            .matrix()
            .abs_diff_eq(before.matrix(), 1e-5));
    }
}

#[test]
fn orbit_keeps_the_grabbed_surface_fixed_under_the_pointer() {
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(560., 900.));
    for orthographic in [false, true] {
        for (field, scale) in [(true, 1.), (false, 0.22)] {
            let mut view = Replay {
                orthographic,
                ..Replay::default()
            };
            let center = vec3(0., 0.25, 0.);
            view.zoom(emath::vec2(70., -90.), rect, 2., field);
            let before = view.build_camera(rect, center, scale, field);
            let hit = vec3(0.16, 0.2, 0.04);
            let mut pivot = view.orbit_offset(
                Some((hit - center, before.position.distance(center))),
                field,
            );
            for angle in [emath::vec2(0.3, -0.2), emath::vec2(-0.1, 0.4)] {
                view.orbit(angle, &mut pivot);
                let after = view.build_camera(rect, center + view.pan * scale, scale, field);
                assert!(after
                    .matrix()
                    .project_point3(hit)
                    .abs_diff_eq(before.matrix().project_point3(hit), 1e-5,));
            }
        }
    }
}
