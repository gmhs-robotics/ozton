use rapier3d_f64::prelude::{RigidBodyHandle, RigidBodySet, Vector};

use super::RubberBand;

pub(crate) struct InstalledBand {
    pub(crate) band: RubberBand,
    pub(crate) anchors: [(RigidBodyHandle, Vector); 2],
}

impl InstalledBand {
    pub(crate) fn step(&self, bodies: &mut RigidBodySet, dt: f64) {
        let [(a, local_a), (b, local_b)] = self.anchors;
        let point_a = bodies[a].position().transform_point(local_a);
        let point_b = bodies[b].position().transform_point(local_b);
        let offset = point_b - point_a;
        let length = offset.length();
        let tension = self.band.tension_at(length);
        if length > 0.0 && tension > 0.0 {
            let impulse = offset / length * (tension * dt);
            bodies[a].apply_impulse_at_point(impulse, point_a, true);
            bodies[b].apply_impulse_at_point(-impulse, point_b, true);
        }
    }
}

#[cfg(test)]
mod tests {
    use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder};

    use super::*;
    use crate::components::mechanical::rubber_band::TensionSample;

    #[test]
    fn band_transfers_force_and_torque_between_off_center_anchors() {
        let mut sim = rapier3d_f64::prelude::PhysicsWorld::default();
        let a = sim.insert_body(RigidBodyBuilder::dynamic());
        let b = sim.insert_body(RigidBodyBuilder::dynamic().translation(Vector::X));
        for body in [a, b] {
            sim.insert_collider(ColliderBuilder::ball(0.1).mass(1.0), Some(body));
            sim.bodies[body].recompute_mass_properties_from_colliders(&sim.colliders);
        }
        let mut installed = InstalledBand {
            band: RubberBand {
                anchors: ["frame".into(), "pod".into()],
                spec: None,
                tension_curve: vec![
                    TensionSample {
                        spacing_m: 0.5,
                        tension_n: 0.0,
                    },
                    TensionSample {
                        spacing_m: 1.0,
                        tension_n: 8.0,
                    },
                ],
            },
            anchors: [(a, Vector::Y * 0.1), (b, Vector::Y * 0.1)],
        };

        installed.step(&mut sim.bodies, 0.001);
        assert!((sim.bodies[a].linvel().x - 0.008).abs() < 1e-9);
        assert!((sim.bodies[b].linvel().x + 0.008).abs() < 1e-9);
        assert!(sim.bodies[a].angvel().z < 0.0);
        assert!(sim.bodies[b].angvel().z > 0.0);

        let v = sim.bodies[a].linvel();
        installed.band.tension_curve[0].spacing_m = 1.0;
        installed.band.tension_curve[1].spacing_m = 1.5;
        installed.step(&mut sim.bodies, 0.001);
        assert_eq!(sim.bodies[a].linvel(), v);
    }
}
