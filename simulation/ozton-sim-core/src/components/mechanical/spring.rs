//! A passive torsion spring and damper mounted at a revolute joint.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spring {
    pub rest_rad: f64,
    pub stiffness_nm_per_rad: f64,
    pub damping_nm_s_per_rad: f64,
}

impl Spring {
    pub(crate) fn valid(self) -> bool {
        self.rest_rad.is_finite()
            && [self.stiffness_nm_per_rad, self.damping_nm_s_per_rad]
                .into_iter()
                .all(|x| x.is_finite() && x >= 0.)
    }
    /// Implicit Euler avoids injecting energy even for a stiff spring on a light arm.
    pub(crate) fn impulse(self, angle: f64, speed: f64, inertia: f64, dt: f64) -> f64 {
        let k = self.stiffness_nm_per_rad;
        let damping = self.damping_nm_s_per_rad + dt * k;
        dt * (k * (self.rest_rad - angle) - damping * speed) / (1. + dt * damping / inertia)
    }
}
