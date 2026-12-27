use super::*;
use crate::catalog::stack;

impl DropPlan {
    /// Check authored placement. The physics world checks actual collider clearance.
    pub fn validate_pose(&self) -> Result<(), crate::simulation::GameError> {
        let depth = X - FRONT;
        let mut radius = if self.cup { stack::CUP_RADIUS_M } else { 0. };
        if self.pin.is_some() {
            radius = radius.max(stack::PIN_DIVIDER_RADIUS_M);
        }
        // Top releases stay centered over the lip. The raised side opening
        // allows the full center range, subject to actual collider clearance.
        let margin = if self.entry == Entry::Top { radius } else { 0. };
        if !(self.inward_m.abs() + margin <= depth && self.north_m.abs() + margin <= HALF_WIDTH) {
            return Err("Center the release inside the loader opening".into());
        }
        if !(0. ..=STROKE).contains(&self.up_m)
            || ![self.yaw_deg, self.tilt_deg, self.roll_deg]
                .into_iter()
                .all(f64::is_finite)
        {
            return Err("Use finite angles and a release height within the loader stroke".into());
        }
        for [inward, north, up] in [
            self.cup.then_some(self.cup_offset_m),
            self.pin.map(|_| self.pin_offset_m),
        ]
        .into_iter()
        .flatten()
        {
            if !((self.inward_m + inward).abs() <= depth
                && (self.north_m + north).abs() <= HALF_WIDTH
                && up.abs() <= STROKE)
            {
                return Err("Keep piece offsets inside the loader placement range".into());
            }
        }
        Ok(())
    }

    pub(super) fn assembly(
        &self,
        west: bool,
        h: f64,
        wall_height_m: f64,
        n: usize,
        velocity: Vector,
    ) -> Release {
        let end = self.loader as usize;
        let side = if west { -1. } else { 1. };
        let y = if end == 0 { -Y } else { Y };
        let q = Rotation::from_rotation_z(self.yaw_deg.to_radians())
            * Rotation::from_rotation_y(self.tilt_deg.to_radians())
            * Rotation::from_rotation_x(self.roll_deg.to_radians());
        let axis = q * Vector::Z;
        let mut pieces = Vec::with_capacity(2);
        if self.cup {
            pieces.push(layout::cup(
                n,
                world_offset(west, self.cup_offset_m).to_array(),
                q,
                self.gray_up,
            ));
        }
        if let Some(color) = self.pin {
            let variant = match color {
                Pin::Red => stack::PIN_RED_YELLOW,
                Pin::Blue => stack::PIN_BLUE_YELLOW,
                Pin::Yellow => stack::PIN_YELLOW,
            };
            let center = if self.cup {
                stack::nested_pin_center_m([0.; 3], axis.to_array(), self.pin_below)
            } else {
                [0.; 3]
            };
            let orientation = if self.color_up {
                q * Rotation::from_rotation_x(std::f64::consts::PI)
            } else {
                q
            };
            pieces.push(layout::pin(
                n + pieces.len(),
                (Vector::from(center) + world_offset(west, self.pin_offset_m)).to_array(),
                orientation,
                variant,
                self.cup.then_some(n),
            ));
        }
        // Place the lowest solid just above the lip, even for tipped and
        // inverted pairs. A back release starts just over the perimeter.
        let bottom = pieces
            .iter()
            .map(|p| {
                let pose = rapier3d_f64::math::Pose::from_parts(
                    Vector::from(p.pos_m),
                    Rotation::from_array(p.quat_xyzw),
                );
                p.default_collider().shape.compute_aabb(&pose).mins.z
            })
            .fold(f64::INFINITY, f64::min);
        let lip = match self.entry {
            Entry::Top => TOP + h,
            Entry::Back => wall_height_m,
        };
        let origin = Vector::new(
            side * (X - self.inward_m),
            y + self.north_m,
            lip + 0.003 + self.up_m - bottom,
        );
        for p in &mut pieces {
            p.pos_m = (origin + Vector::from(p.pos_m)).to_array();
        }
        Release {
            source: end,
            pieces,
            velocity_mps: [-side * velocity.x, velocity.y, velocity.z],
        }
    }
}

fn world_offset(west: bool, [inward, north, up]: [f64; 3]) -> Vector {
    Vector::new(if west { inward } else { -inward }, north, up)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tilted_stack_seats_the_pin_along_either_end_of_the_cup()
    -> Result<(), crate::simulation::GameError> {
        for below in [false, true] {
            let plan = DropPlan {
                pin: Some(Pin::Blue),
                cup: true,
                pin_below: below,
                color_up: true,
                tilt_deg: 35.,
                yaw_deg: 70.,
                ..DropPlan::default()
            };
            let pieces = plan.raised_preview(false, 0.16).pieces;
            let [cup, pin] = &pieces[..] else {
                return Err("expected one stack".into());
            };
            let axis = Rotation::from_array(cup.quat_xyzw) * Vector::Z;
            let delta = Vector::from(pin.pos_m) - Vector::from(cup.pos_m);
            let sign = if below { -1. } else { 1. };
            assert!((delta - sign * stack::NESTED_PIN_OFFSET_M * axis).length() < 1e-9);
            assert_eq!(pin.nested_in, Some(0));
        }
        Ok(())
    }

    #[test]
    fn raised_side_gap_preserves_tilt_and_independent_piece_offsets() {
        let base = DropPlan {
            entry: Entry::Back,
            pin: Some(Pin::Blue),
            cup: true,
            tilt_deg: 35.,
            inward_m: 0.015,
            ..DropPlan::default()
        };
        let edited = DropPlan {
            cup_offset_m: [0., -0.006, 0.],
            pin_offset_m: [0.008, 0.004, 0.02],
            ..base
        };
        assert!(edited.validate_pose().is_ok());
        assert!(
            DropPlan {
                entry: Entry::Top,
                ..edited
            }
            .validate_pose()
            .is_err()
        );
        for west in [true, false] {
            let before = base.raised_preview(west, 0.16).pieces;
            let after = edited.raised_preview(west, 0.16).pieces;
            let relative = |pieces: &[crate::simulation::GamePieceSpec]| {
                Vector::from(pieces[1].pos_m) - Vector::from(pieces[0].pos_m)
            };
            let delta = relative(&after) - relative(&before);
            let expected = world_offset(west, [0.008, 0.010, 0.02]);
            assert!((delta - expected).length() < 1e-9);
            assert_ne!(after[0].quat_xyzw, Rotation::IDENTITY.to_array());
        }
    }
}
