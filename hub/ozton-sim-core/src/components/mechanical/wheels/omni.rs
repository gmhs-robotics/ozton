//! Free rollers carry lateral velocity. Without measured roller geometry use the
//! negligible-inertia limit, retaining rolling resistance and bearing drag.
use serde::{Deserialize, Serialize};

use super::{Contact, WheelSize};
use crate::{PhysicsParams, WheelSurfaceKind::Omni};

/// The 2-inch wheel is also identified by its individual kit part number.
pub(super) fn product_sku(sku: &str) -> &str {
    match sku {
        "276-9044-000" => "276-9044",
        _ => sku,
    }
}

pub const SIZES: &[WheelSize] = &[
    WheelSize::new("276-9044", Omni, 2., 90.),
    WheelSize::new("276-8106", Omni, 2.75, 70.),
    WheelSize::new("276-8026", Omni, 3.25, 60.),
    WheelSize::new("276-8107", Omni, 4., 105.),
];

/// Provisional rolling resistance and bearing drag in N/(m/s).
pub const DEFAULT_RESISTANCE: f64 = 0.07;
pub const DEFAULT_VISCOUS_DRAG: f64 = 0.15;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rollers {
    /// Equally spaced contact positions around the rim, including staggered rows.
    pub count: u8,
    pub radius_m: f64,
    /// Spin inertia of one roller about its own bearing.
    pub inertia_kg_m2: f64,
}

impl Rollers {
    fn effective_mass(self) -> f64 {
        self.inertia_kg_m2 / self.radius_m.powi(2)
    }

    pub(super) fn valid(self, wheel_radius: f64) -> bool {
        self.count > 0
            && self.radius_m > 0.
            && self.radius_m < wheel_radius
            && self.effective_mass().is_finite()
            && self.effective_mass() > 0.
    }
}

#[derive(Debug)]
pub(crate) struct RollerBank {
    mass: f64,
    speeds: Vec<f64>,
}

impl RollerBank {
    pub(crate) fn new(rollers: Rollers) -> Self {
        Self {
            mass: rollers.effective_mass(),
            speeds: vec![0.; rollers.count.into()],
        }
    }

    /// Integrate viscous bearing drag once per tick, including unloaded rollers.
    pub(crate) fn coast(&mut self, drag: f64, dt: f64) {
        let decay = (-drag * dt / self.mass).exp();
        for v in &mut self.speeds {
            *v *= decay;
        }
    }

    pub(crate) fn contact(&mut self, angle: f64) -> RollerContact<'_> {
        let count = self.speeds.len() as f64;
        let index = (angle / std::f64::consts::TAU * count)
            .round()
            .rem_euclid(count) as usize;
        RollerContact {
            speed: &mut self.speeds[index],
            mass: self.mass,
        }
    }
}

pub(crate) struct RollerContact<'a> {
    speed: &'a mut f64,
    mass: f64,
}

fn resist(momentum: f64, resistance: f64) -> f64 {
    momentum - momentum.clamp(-resistance, resistance)
}

impl RollerContact<'_> {
    pub(super) fn slip(&self, lateral_speed: f64) -> f64 {
        lateral_speed - *self.speed
    }

    /// Solve for matching rim and lateral velocities. Coulomb bearing resistance
    /// can hold a stationary roller. Rubber grip bounds the impulse during skid.
    fn impulse(&self, c: &Contact, resistance: f64) -> f64 {
        let k = c.inv_mass_lateral;
        let momentum = self.mass * *self.speed + c.lateral_slip / k;
        let matched = resist(momentum, resistance) / (self.mass + 1. / k);
        (matched - c.lateral_slip) / k
    }

    /// Use the actual impulse after the shared grip ellipse has limited it.
    pub(super) fn apply(self, impulse: f64, resistance: f64) {
        *self.speed = resist(self.mass * *self.speed - impulse, resistance) / self.mass;
    }
}

pub(super) fn resistance(c: &Contact, p: &PhysicsParams) -> f64 {
    p.roller_resistance.max(0.) * c.normal_impulse
}

pub(super) fn lateral(
    c: &Contact,
    p: &PhysicsParams,
    drag_dt: f64,
    roller: Option<&RollerContact<'_>>,
    grip: f64,
) -> f64 {
    let bearing = resistance(c, p);
    let (impulse, cap) = match roller {
        Some(r) => (r.impulse(c, bearing), grip),
        None => (
            -c.lateral_slip / c.inv_mass_lateral,
            (bearing + drag_dt * c.lateral_slip.abs()).min(grip),
        ),
    };
    impulse.clamp(-cap, cap)
}
