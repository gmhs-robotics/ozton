use egui_macroquad::egui as eg;
use macroquad::prelude::*;

use super::{Replay, DEFAULT_CAMERA_DISTANCE};
use crate::{log::Session, models, scene};

impl Replay {
    pub fn render(
        &self,
        rect: eg::Rect,
        s: &Session,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
    ) {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        // egui points and Macroquad screen coordinates may differ on HiDPI screens.
        let target = if self.follow {
            scene::estimate_at(s, self.t).map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, 0.0))
        } else {
            Vec3::ZERO
        } + self.pan;
        if !self.activate_camera(rect, target, 1.0) {
            return;
        }
        scene::draw(
            s,
            cfg,
            self.t,
            &self.layers,
            self.future,
            self.ranges,
            self.reference,
            assets,
            robot_model,
            self.layout,
        );
        set_default_camera();
    }

    pub fn render_live(
        &self,
        rect: eg::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        pose: Option<[f32; 3]>,
    ) {
        if self.activate_camera(rect, self.pan, 1.0) {
            if let Some(assets) = assets {
                scene::draw_field(cfg, assets, scene::FieldLayout::Match);
            }
            if let Some(position) = pose {
                scene::draw_live_robot(position, cfg, robot_model);
            }
            set_default_camera();
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_sim(
        &self,
        rect: eg::Rect,
        session: Option<&Session>,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        field_layout: Option<scene::FieldLayout>,
        dynamic_pieces: Option<&[scene::DynamicPiece]>,
        truth_3d: Option<scene::TruthPose3D>,
        bodies: Option<&std::collections::BTreeMap<String, ozton_sim_core::protocol::BodyPose>>,
        score: Option<&ozton_sim_core::ScoreBreakdown>,
        screen_plane: Option<ozton_sim_core::protocol::ScreenPlane>,
        colliding: bool,
        truth_trail: &[[f32; 3]],
    ) {
        let target = if self.follow {
            truth_3d.map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, p.z))
        } else {
            Vec3::ZERO
        } + self.pan;
        if !self.activate_camera(rect, target, 1.0) {
            return;
        }
        scene::draw_sim(
            session,
            cfg,
            self.t,
            &self.layers,
            self.ranges,
            self.reference,
            assets,
            robot_model,
            field_layout.unwrap_or(self.layout),
            dynamic_pieces,
            truth_3d,
            bodies,
            score,
            screen_plane.is_some(),
            colliding,
            truth_trail,
        );
        if let Some(plane) = screen_plane {
            self.brain_screen.draw(plane);
        }
        set_default_camera();
    }

    pub fn render_setup(
        &self,
        rect: eg::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot: Option<&models::RobotModel>,
        show_field: bool,
    ) {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        let (center, scale) = if show_field {
            (Vec3::ZERO, 1.0)
        } else {
            let (min, max) = robot.map_or_else(
                || {
                    let center = scene::ground(
                        cfg.robot_center_right_m,
                        cfg.robot_center_forward_m,
                        cfg.robot_height_m * 0.5,
                    );
                    let half =
                        vec3(cfg.robot_width_m, cfg.robot_height_m, cfg.robot_length_m) * 0.5;
                    (center - half, center + half)
                },
                models::RobotModel::bounds,
            );
            let vertical = 22.5_f32.to_radians();
            let horizontal = (vertical.tan() * rect.width() / rect.height()).atan();
            let radius = (max - min).length() * 0.5;
            let distance = radius * 1.2 / vertical.min(horizontal).sin();
            (
                (min + max) * 0.5,
                distance.max(0.1) / DEFAULT_CAMERA_DISTANCE,
            )
        };
        if self.activate_camera(rect, center + self.pan * scale, scale) {
            if let Some(assets) = assets.filter(|_| show_field) {
                scene::draw_field(cfg, assets, scene::FieldLayout::Match);
            }
            scene::draw_setup(cfg, robot);
            set_default_camera();
        }
    }

    fn activate_camera(&self, rect: eg::Rect, target: Vec3, scale: f32) -> bool {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return false;
        }
        let distance = self.distance * scale;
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
        scene::set_camera_scale(position, self.top.then_some(distance));
        set_camera(&Camera3D {
            position,
            target,
            up: if self.top {
                vec3(0.0, 0.0, -1.0)
            } else {
                Vec3::Y
            },
            projection: if self.top {
                Projection::Orthographics
            } else {
                Projection::Perspective
            },
            fovy: if self.top {
                distance
            } else {
                45.0_f32.to_radians()
            },
            z_near: 0.08 * scale.min(1.0),
            z_far: 35.0 * scale.max(1.0),
            aspect: Some(rect.width() / rect.height()),
            viewport: Some(scene::viewport(rect)),
            ..Default::default()
        });
        true
    }
}
