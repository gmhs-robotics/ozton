//! Spawn once per field reset, after field jitter and before the first physics step.
use rapier3d_f64::{
    math::{Pose, Rotation, Vector},
    parry::{bounding_volume::BoundingVolume, query},
};

use super::{CompetitionField, PhysicsWorld, world};
use crate::{GamePieceSpec, SpecError, spec::PreloadSpec};

pub(super) fn resolve(
    field: &dyn CompetitionField,
    spec: &PreloadSpec,
) -> Result<GamePieceSpec, SpecError> {
    let mut piece = field.preload(&spec.item).ok_or_else(|| {
        SpecError::Validation(format!(
            "Unknown preload {:?} for {}",
            spec.item,
            field.id()
        ))
    })?;
    let norm = spec.quat_xyzw.iter().map(|v| v * v).sum::<f64>();
    if !spec.center_m.iter().all(|v| v.is_finite()) || !norm.is_finite() || (norm - 1.).abs() > 1e-6
    {
        return Err(SpecError::Validation(
            "Preload needs a finite center and unit quaternion".into(),
        ));
    }
    piece.pos_m = spec.center_m;
    piece.quat_xyzw = spec.quat_xyzw;
    Ok(piece)
}

impl PhysicsWorld {
    // A new world already contains the stowed mechanism. On a full reset the
    // same stowed fit was checked at launch, but the field pose can change.
    pub(super) fn validate_preload(
        &self,
        scene: &world::PhysicsScene,
        (x, y, heading): (f64, f64, f64),
        installed: bool,
    ) -> Result<(), SpecError> {
        let Some(piece) = &self.preload else {
            return Ok(());
        };
        let origin = Pose::from_parts(Vector::new(x, y, 0.), Rotation::from_rotation_z(heading));
        let shape = piece.collider(&Default::default()).build();
        let at = origin * world::pose(piece.pos_m, piece.quat_xyzw) * *shape.position();
        let bounds = shape.shape().compute_aabb(&at);
        let [hx, hy] = self.field_spec.half_extents_m;
        if bounds.mins.x < -hx
            || bounds.maxs.x > hx
            || bounds.mins.y < -hy
            || bounds.maxs.y > hy
            || bounds.mins.z < -super::CONTACT_TOLERANCE_M
        {
            return Err(SpecError::Validation(
                "Preload outside the field or below the floor".into(),
            ));
        }
        let own = installed.then(|| scene.pieces[self.field_spec.pieces.len()]);
        for (handle, c) in scene.sim.colliders.iter() {
            if c.is_sensor()
                || !c.is_enabled()
                || (own.is_some() && c.parent() == own)
                || !bounds.intersects(&c.compute_aabb())
            {
                continue;
            }
            let Some(hit) = query::contact(&at, shape.shape(), c.position(), c.shape(), 0.)
                .map_err(|_| SpecError::Validation("Cannot check preload clearance".into()))?
            else {
                continue;
            };
            // Rubber may compress radially. The hub and rigid hardware cannot.
            let stroke = if installed {
                self.robot_physics.flex.stroke(handle, c, hit.normal2)
            } else {
                0.
            };
            if -hit.dist > stroke + super::CONTACT_TOLERANCE_M {
                return Err(SpecError::Validation(format!(
                    "Preload exceeds rigid clearance by {:.2} mm",
                    (-hit.dist - stroke) * 1000.
                )));
            }
        }
        Ok(())
    }

    pub(super) fn insert_preload(&mut self) {
        let Some(mut piece) = self.preload.clone() else {
            return;
        };
        let chassis = &self.engine.sim.bodies[self.robot_physics.chassis];
        let pose = *chassis.position() * world::pose(piece.pos_m, piece.quat_xyzw);
        piece.pos_m = pose.translation.into();
        piece.quat_xyzw = pose.rotation.to_array();
        let default = Default::default();
        let material = self
            .field_impl
            .components()
            .map(|c| &c.pieces)
            .unwrap_or(&default);
        self.engine.insert_piece(&piece, material);
        let mut state = piece.state(self.pieces.len());
        state.is_preload = true;
        self.pieces.push(state);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::PinHalfColor::{Blue, Yellow};

    #[test]
    fn rejects_a_pin_inside_stock_geometry() {
        let robot = super::super::setup_tests::drivetrain();
        let start = (0.9, 0.9, 0.);
        let spec = PreloadSpec {
            item: "red_yellow_pin".into(),
            center_m: [-0.3019, -0.3019, 0.168],
            quat_xyzw: Rotation::IDENTITY.to_array(),
        };
        let result = PhysicsWorld::new_with_preload(robot, "override_match", start, 1, Some(&spec));
        assert!(matches!(result, Err(SpecError::Validation(s)) if s.contains("rigid clearance")));
    }

    #[test]
    fn loose_pin_follows_start_and_world_reset_only() {
        let robot = super::super::setup_tests::drivetrain();
        let spec = PreloadSpec {
            item: "blue_yellow_pin".into(),
            center_m: [0., 0.4, 0.7],
            quat_xyzw: Rotation::from_rotation_x(-FRAC_PI_2).to_array(),
        };
        let mut world = PhysicsWorld::new_with_preload(
            robot,
            "override_match",
            (0.9, 0.9, FRAC_PI_2),
            1,
            Some(&spec),
        )
        .unwrap();
        let n = world.field_spec.pieces.len();
        let pin = &world.pieces[n];
        assert!(pin.is_preload);
        assert!(world.pieces[..n].iter().all(|p| !p.is_preload));
        assert_eq!(pin.pin_halves, Some([Blue, Yellow]));
        assert!((pin.pos_m[0] - 0.5).abs() < 1e-6);
        assert!((Rotation::from_array(pin.quat_xyzw) * Vector::Z + Vector::X).length() < 1e-6);
        world.step(0.1, true);
        assert!(world.pieces[n].pos_m[2] < 0.69);
        world.reset_pose(-0.9, 0.9, 0.).unwrap();
        assert_eq!(world.pieces.len(), n + 1);
        assert!((world.pieces[n].pos_m[0] - 0.5).abs() < 1e-6);
        world.reset_world((-0.9, 0.9, 0.)).unwrap();
        assert_eq!(world.pieces.len(), n + 1);
        assert!((world.pieces[n].pos_m[1] - 1.3).abs() < 1e-6);
        assert!((world.pieces[n].pos_m[2] - 0.7).abs() < 1e-6);
        // The center fits but the yellow tip crosses the perimeter. Reject
        // the reset before changing the previous world.
        let y = world.field_spec.half_extents_m[1] - 0.45;
        assert!(matches!(
            world.reset_world((-0.9, y, 0.)),
            Err(SpecError::Validation(s)) if s.contains("Preload outside")
        ));
        assert!((world.pieces[n].pos_m[1] - 1.3).abs() < 1e-6);
        let mut bad = spec.clone();
        bad.quat_xyzw = [0.; 4];
        assert!(resolve(world.field_impl.as_ref(), &bad).is_err());
        bad = spec;
        bad.item = "unknown".into();
        assert!(resolve(world.field_impl.as_ref(), &bad).is_err());
    }
}
