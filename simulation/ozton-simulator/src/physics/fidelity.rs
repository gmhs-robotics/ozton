use super::PhysicsWorld;
use crate::components::wheel::omni::RollerBank;

impl PhysicsWorld {
    pub(super) fn apply_solver_settings(&mut self) {
        let fidelity = self.robot.physics.fidelity;
        for band in self.robot_physics.rubber_bands.values_mut() {
            band.set_resolution(&mut self.engine.sim, fidelity.band_segments());
        }
        let friction = if fidelity.drag_and_stiction {
            self.robot.physics.bearing_stiction_nm
        } else {
            0.
        };
        self.robot_physics.mechanics.set_bearing_friction(
            &self.robot_physics.hinges,
            &mut self.engine.sim,
            friction,
        );
        let params = &mut self.engine.sim.integration_parameters;
        // Keep the detailed model's 2 mm prediction. Interactive contacts use
        // Rapier's 4:1 prediction to allowed-error ratio at robot scale.
        params.normalized_prediction_distance = if fidelity.fast_dynamics {
            4.0 * super::CONTACT_TOLERANCE_M
        } else {
            0.002
        } / params.length_unit;
        params.num_solver_iterations = fidelity.solver_quality.iterations();
        params.num_internal_pgs_iterations = 1 + usize::from(fidelity.extra_contact_pass);
        params.num_internal_stabilization_iterations =
            1 + usize::from(fidelity.extra_stabilization);
        params.contact_clustering = fidelity.contact_clustering;
        params.contact_recycling = fidelity.contact_recycling;
        params.warmstart_joints = fidelity.warmstart_joints;
        for entry in &mut self.robot_physics.wheel_colliders {
            // With no bank the contact solver uses its zero-inertia model, retaining
            // lateral rolling resistance. Never revive stale roller momentum.
            if !fidelity.roller_inertia {
                entry.rollers = None;
            } else if entry.rollers.is_none() {
                entry.rollers = entry.wheel.rollers.map(RollerBank::new);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RobotCadBundle, SimFidelity, spec::SolverQuality};

    #[test]
    fn old_fidelity_settings_keep_standard_solver() {
        let legacy: SimFidelity = serde_json::from_str(r#"{"sensor_noise":false}"#).unwrap();
        assert_eq!(legacy.solver_quality.iterations(), 8);
        assert!(!legacy.fast_dynamics);
        assert!(legacy.roller_inertia);
        let driving = SimFidelity::driving();
        let json = serde_json::to_string(&driving).unwrap();
        assert_eq!(serde_json::from_str::<SimFidelity>(&json).unwrap(), driving);
        assert!(!legacy.sensor_noise);
        assert!(serde_json::from_str::<SimFidelity>(r#"{"solver_quality":0}"#).is_err());
    }

    #[test]
    fn solver_quality_applies_live_and_survives_reset() {
        let bundle = RobotCadBundle::load_from_dir(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
            None,
        )
        .unwrap();
        let pose = (0., 0., 0.);
        let mut world =
            PhysicsWorld::new(bundle.compile().unwrap(), "override_match", pose, 42).unwrap();
        for quality in SolverQuality::ALL {
            let mut next = SimFidelity::fast_auton();
            next.solver_quality = quality;
            world.set_fidelity(next);
            world.step(0.005, true);
            assert_eq!(
                world
                    .engine
                    .sim
                    .integration_parameters
                    .num_solver_iterations,
                quality.iterations()
            );
            assert!(
                world
                    .robot_physics
                    .wheel_colliders
                    .iter()
                    .all(|wheel| wheel.rollers.is_none())
            );
            world.reset_world(pose);
            assert_eq!(
                world
                    .engine
                    .sim
                    .integration_parameters
                    .num_solver_iterations,
                quality.iterations()
            );
            assert!(world.chassis.z_m.is_finite());
        }
        world.set_fidelity(SimFidelity::realistic());
        assert_eq!(
            world
                .engine
                .sim
                .integration_parameters
                .num_solver_iterations,
            8
        );
        assert!(
            world
                .robot_physics
                .wheel_colliders
                .iter()
                .all(|wheel| wheel.rollers.is_some() == wheel.wheel.rollers.is_some())
        );
    }
}
