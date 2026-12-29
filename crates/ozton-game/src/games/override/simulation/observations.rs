//! Translate physical measurements into game state for scoring and replay.
use rapier3d_f64::prelude::{RigidBody, Vector};

use super::*;
use crate::simulation::ToggleSpec;

impl ToggleSpec {
    pub fn state(&self) -> DynamicToggleState {
        DynamicToggleState {
            id: self.id.clone(),
            quadrant: self.quadrant.clone(),
            state: self.initial_state,
            angle_rad: self.initial_state.angle(),
            angular_speed_radps: 0.,
            axle_offset_m: [0.; 3],
            axle_speed_mps: 0.,
            touched_by_robot: false,
        }
    }
}
impl DynamicToggleState {
    pub fn update(&mut self, spec: &ToggleSpec, rb: &RigidBody) {
        let axis = Vector::from(spec.hinge_axis).normalize_or(Vector::X);
        let angle = ozton_rigid_body::hinge_angle(rb.position().rotation, axis);
        let angle = angle.sin().atan2(angle.cos());
        self.angle_rad = angle;
        self.angular_speed_radps = rb.angvel().dot(axis);
        let center = Vector::from(spec.center_m);
        self.axle_offset_m = (rb.translation() - center).to_array();
        self.axle_speed_mps = rb.linvel().length();
        self.state = ToggleState::nearest(angle);
    }
}
impl DynamicPieceState {
    pub fn update(&mut self, rb: &RigidBody) {
        let pos = rb.position();
        let lv = rb.linvel();
        let av = rb.angvel();
        self.pos_m = [pos.translation.x, pos.translation.y, pos.translation.z];
        self.quat_xyzw = pos.rotation.to_array();
        self.vel_mps = [lv.x, lv.y, lv.z];
        self.angvel_radps = [av.x, av.y, av.z];
        let disp = (self.pos_m[0] - self.init_pos_m[0]).hypot(self.pos_m[1] - self.init_pos_m[1]);
        self.moved = !self.static_body && disp > 0.015;
        self.captured_by = None;
    }
}
