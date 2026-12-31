//! Passive rollers carry lateral momentum independently of the wheel axle.
use serde::{Deserialize, Serialize};

use super::{Wheel, WheelSize};
use crate::{WheelSurfaceKind::Omni, engineering::wheel, materials::FrictionPair};

pub const SIZES: &[WheelSize] = &WheelSize::table(Omni, wheel::OMNI_SIZES);

/// Provisional rolling resistance and bearing drag in N/(m/s).
pub const DEFAULT_RESISTANCE: f64 = wheel::DEFAULT_RESISTANCE;
pub const DEFAULT_VISCOUS_DRAG: f64 = wheel::DEFAULT_VISCOUS_DRAG;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rollers {
    /// Equally spaced contact positions around the rim, including staggered rows.
    pub count: usize,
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
pub struct RollerBank {
    mass: f64,
    speeds: Vec<f64>,
}

impl RollerBank {
    pub fn new(rollers: Rollers) -> Self {
        Self {
            mass: rollers.effective_mass(),
            speeds: vec![0.; rollers.count],
        }
    }

    /// Without resolved roller geometry, carry one equivalent rim speed. For a
    /// solid cylindrical roller I/r² = m/2, so this needs no invented radius.
    pub fn from_wheel_mass(mass_kg: f64) -> Self {
        Self {
            mass: 0.5 * wheel::ROLLER_MASS_FRACTION * mass_kg,
            speeds: vec![0.],
        }
    }

    /// Integrate viscous bearing drag once per tick, including unloaded rollers.
    pub fn coast(&mut self, drag: f64, dt: f64) {
        let decay = libm::exp(-drag * dt / self.mass);
        for v in &mut self.speeds {
            *v *= decay;
        }
    }

    pub fn contact(&mut self, angle: f64) -> RollerContact<'_> {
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

pub struct RollerContact<'a> {
    speed: &'a mut f64,
    mass: f64,
}

fn resist(momentum: f64, resistance: f64) -> f64 {
    momentum - momentum.clamp(-resistance, resistance)
}

impl RollerContact<'_> {
    /// Solve for matching rim and lateral velocities. Coulomb bearing resistance
    /// can hold a stationary roller. Rubber grip bounds the impulse during skid.
    pub fn impulse(
        self,
        wheel: Wheel,
        lateral_speed: f64,
        inverse_mass: f64,
        normal_impulse: f64,
        friction: FrictionPair,
        drag: bool,
    ) -> f64 {
        let resistance = if drag {
            wheel.roller_resistance_coeff.unwrap_or(DEFAULT_RESISTANCE) * normal_impulse
        } else {
            0.
        };
        let grip = wheel.traction(lateral_speed - *self.speed, friction) * normal_impulse;
        let momentum = self.mass * *self.speed + lateral_speed / inverse_mass;
        let matched = resist(momentum, resistance) / (self.mass + 1. / inverse_mass);
        let impulse = ((matched - lateral_speed) / inverse_mass).clamp(-grip, grip);
        *self.speed = resist(self.mass * *self.speed - impulse, resistance) / self.mass;
        impulse
    }
}

#[test]
fn unloaded_bearings_still_exchange_finite_roller_momentum() {
    let mut bank = RollerBank::from_wheel_mass(0.09);
    let grip = FrictionPair {
        peak: 1.,
        sliding: 1.,
    };
    let impulse = bank
        .contact(0.)
        .impulse(Wheel::default(), 1., 1., 1., grip, false);
    assert!(impulse < 0. && impulse > -1.);
    assert!((1. + impulse - bank.speeds[0]).abs() < 1e-12);
    assert!((impulse + bank.mass * bank.speeds[0]).abs() < 1e-12);
    bank.coast(DEFAULT_VISCOUS_DRAG, 0.01);
    assert!(bank.speeds[0] < 1. + impulse);
}
