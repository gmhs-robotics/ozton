use super::PhysicsWorld;

impl PhysicsWorld {
    pub(super) fn apply_solver_settings(&mut self) {
        let fidelity = self.robot.physics.fidelity;
        for band in self.robot_physics.rubber_bands.values_mut() {
            band.set_resolution(&mut self.engine.sim, fidelity.band_segments());
        }
        self.robot_physics.mechanics.set_bearing_friction(
            &self.robot_physics.hinges,
            &mut self.engine.sim,
            &self.motors,
            fidelity
                .drag_and_stiction
                .then_some(self.robot.physics.bearing_stiction_nm),
        );
        self.engine.set_contact_resolution(fidelity.resolution());
        self.engine.contacts_initialized = false;
        self.engine
            .bounds
            .bind(&self.engine.sim, &self.robot_physics);
    }
}

impl super::world::PhysicsScene {
    pub(super) fn set_contact_resolution(&mut self, resolution: crate::spec::PhysicsResolution) {
        let grouped = resolution.contacts.interval_ms() > 1;
        let params = &mut self.sim.integration_parameters;
        params.num_solver_iterations = resolution.solver_iterations();
        // Keep the detailed model's 2 mm prediction. Interactive contacts use
        // Rapier's 4:1 prediction to allowed-error ratio at robot scale.
        params.normalized_prediction_distance = if grouped {
            4.0 * super::CONTACT_TOLERANCE_M
        } else {
            0.002
        } / params.length_unit;

        // At longer timesteps use Rapier's default static contacts
        // and predict contacts in the joint solve. Hard CCD independently
        // clamps links after the solve, which can pull an assembly apart.
        let settings = if grouped {
            Default::default()
        } else {
            super::world::integration_parameters()
        };
        // Four accumulated motor ticks require another pressure solve to
        // keep loaded channel flanges apart. At shorter interactive intervals
        // use Rapier's default sweep count with more frequent pose updates.
        params.num_internal_pgs_iterations = if resolution.contacts.interval_ms() == 4 {
            super::world::integration_parameters().num_internal_pgs_iterations
        } else {
            settings.num_internal_pgs_iterations
        };
        params.static_contact_softness = settings.static_contact_softness;
        configure_band_contacts(params);
        params.max_ccd_substeps = if grouped {
            0
        } else {
            settings.max_ccd_substeps
        };
        self.ccd_prediction = if grouped {
            params.max_linear_velocity()
                * resolution.contacts.interval_ms() as f64
                * super::PHYSICS_TICK.as_secs_f64()
        } else {
            0.
        };
        for (_, body) in self.sim.bodies.iter_mut() {
            if body.is_dynamic() && body.soft_body().is_none() {
                body.set_soft_ccd_prediction(self.ccd_prediction);
            }
        }
    }
}

fn configure_band_contacts(params: &mut rapier3d_f64::prelude::IntegrationParameters) {
    use rapier3d_f64::dynamics::SpringCoefficients;

    // The band springs already model compliance. Softening the normal constraint
    // again lets a loaded, light wire indent a thin solid past its far face. Use
    // Rapier’s effectively rigid joint frequency as the minimum for soft contacts.
    let base_frequency = params
        .contact_softness
        .natural_frequency
        .min(params.static_contact_softness.natural_frequency);
    params.soft_bodies.contact_stiffening =
        SpringCoefficients::<f64>::joint_defaults().natural_frequency / base_frequency;
}

#[cfg(test)]
mod tests {
    use crate::{SimFidelity, spec::PhysicsQuality};

    #[test]
    fn custom_detail_is_independent_and_round_trips() {
        use crate::spec::{PhysicsDetail, PhysicsResolution};
        for contacts in PhysicsDetail::ALL {
            for bands in PhysicsDetail::ALL {
                let mut last = 0;
                for solver in PhysicsDetail::ALL {
                    let resolution = PhysicsResolution {
                        contacts,
                        bands,
                        solver,
                    };
                    let f = SimFidelity {
                        resolution: Some(resolution),
                        ..Default::default()
                    };
                    let encoded = serde_json::to_string(&f).unwrap();
                    assert_eq!(serde_json::from_str::<SimFidelity>(&encoded).unwrap(), f);
                    assert_eq!(f.band_segments(), bands.band_segments());
                    assert_eq!(f.resolution().contacts, contacts);
                    assert!(resolution.solver_iterations() > last);
                    last = resolution.solver_iterations();
                    assert!(contacts.interval_ms() * 1000 <= last * 400);
                }
            }
        }
    }

    #[test]
    fn saved_settings_and_monotone_resolution() {
        let old: SimFidelity =
            serde_json::from_str(r#"{"sensor_noise":false,"solver_quality":{"passes":10}}"#)
                .unwrap();
        assert_eq!(old.quality, PhysicsQuality::Performance);
        assert!(!old.sensor_noise);
        assert!(serde_json::from_str::<SimFidelity>(r#"{"quality":"bogus"}"#).is_err());
        for q in PhysicsQuality::ALL {
            let f = SimFidelity {
                quality: q,
                ..Default::default()
            };
            let encoded = serde_json::to_string(&f).unwrap();
            assert_eq!(serde_json::from_str::<SimFidelity>(&encoded).unwrap(), f);
        }
        for pair in PhysicsQuality::ALL.windows(2) {
            let [a, b] = [pair[0].resolution(), pair[1].resolution()];
            assert_ne!(a, b);
            assert!(a.contacts.interval_ms() >= b.contacts.interval_ms());
            assert!(a.bands.band_segments() <= b.bands.band_segments());
            assert!(
                a.solver_iterations() * b.contacts.interval_ms()
                    <= b.solver_iterations() * a.contacts.interval_ms()
            );
        }
    }
}
