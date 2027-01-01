mod flex;
pub use flex::{FlexWheel, Pads, Tread};
pub mod omni;
pub mod traction {
    //! A continuous tread resists lateral movement directly at the contact patch.
    use super::WheelSize;
    use crate::{WheelSurfaceKind::Traction, engineering::wheel};

    pub const SIZES: &[WheelSize] = &WheelSize::table(Traction, wheel::TRACTION_SIZES);
}
use serde::{Deserialize, Serialize};

use crate::{
    BodySpec, ColliderSpec, ColliderSurface, PhysicsParams, WheelSurfaceKind,
    engineering::wheel,
    materials::{DEFAULT_PEAK_SLIP_MPS, FrictionPair},
    spec::INCH_M,
};

pub const DEFAULT_ROLLING_RESISTANCE: f64 = wheel::DEFAULT_ROLLING_RESISTANCE;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Wheel {
    /// Installed tread correction to the tire/EVA material pair.
    pub foam_grip_scale: Option<f64>,
    pub roller_resistance_coeff: Option<f64>,
    pub peak_slip_mps: Option<f64>,
    pub rolling_resistance_coeff: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rollers: Option<omni::Rollers>,
    pub roller_viscous_drag: Option<f64>,
}
impl BodySpec {
    /// Several treads can share an axle. Identify those by CAD occurrence
    /// while a single wheel retains its existing link profile.
    pub fn wheel_id(&self, occurrence: &[String]) -> String {
        if !occurrence.is_empty()
            && self.colliders.iter().any(|collider| {
                collider.occurrence != occurrence
                    && matches!(collider.surface, ColliderSurface::AnisotropicWheel { .. })
            })
        {
            FlexWheel::key(occurrence)
        } else {
            self.id.clone()
        }
    }

    pub fn wheel_contacts(
        &self,
    ) -> impl Iterator<Item = (String, &ColliderSpec, WheelSurfaceKind, f64)> {
        self.colliders
            .iter()
            .filter_map(|collider| match collider.surface {
                ColliderSurface::AnisotropicWheel { kind, radius_m, .. } => Some((
                    self.wheel_id(&collider.occurrence),
                    collider,
                    kind,
                    radius_m,
                )),
                _ => None,
            })
    }
}

impl Wheel {
    pub fn drag(self, p: &PhysicsParams) -> f64 {
        if p.fidelity.drag_and_stiction {
            self.roller_viscous_drag
                .unwrap_or(omni::DEFAULT_VISCOUS_DRAG)
        } else {
            0.
        }
    }

    pub(crate) fn valid(self, kind: WheelSurfaceKind, radius_m: f64) -> bool {
        [
            self.foam_grip_scale,
            self.roller_resistance_coeff,
            self.rolling_resistance_coeff,
            self.roller_viscous_drag,
        ]
        .into_iter()
        .flatten()
        .all(|v| v.is_finite() && v >= 0.)
            && self
                .rollers
                .is_none_or(|r| kind == WheelSurfaceKind::Omni && r.valid(radius_m))
            && self.peak_slip_mps.is_none_or(|v| v.is_finite() && v > 0.)
    }

    pub fn traction(self, slip: f64, friction: FrictionPair) -> f64 {
        friction.at_slip(slip, self.peak_slip_mps.unwrap_or(DEFAULT_PEAK_SLIP_MPS))
    }

    /// A shifted normal reaction produces a moment opposing rotation on the floor.
    pub fn rolling_impulse(
        self,
        p: &PhysicsParams,
        normal_impulse: f64,
        radius_m: f64,
        spin: f64,
        inv_inertia: f64,
    ) -> f64 {
        if !p.fidelity.drag_and_stiction || inv_inertia <= 0. {
            return 0.;
        }
        let coefficient = self
            .rolling_resistance_coeff
            .unwrap_or(DEFAULT_ROLLING_RESISTANCE)
            .max(0.);
        let cap = coefficient * normal_impulse * radius_m;
        (-spin / inv_inertia).clamp(-cap, cap)
    }
}

impl Wheel {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, wheel) in profiles {
            let mut surfaces = robot
                .bodies
                .iter()
                .flat_map(|body| body.wheel_contacts())
                .filter_map(|(key, _, kind, radius)| (key == *id).then_some((kind, radius)))
                .peekable();
            if surfaces.peek().is_none()
                || !surfaces.all(|(kind, radius)| wheel.valid(kind, radius))
            {
                return Err(format!("invalid wheel profile {id}").into());
            }
        }
        Ok(())
    }
    pub(crate) fn apply_fit(
        robot: &mut crate::SimRobotSpec,
        calibration: &ozton_robot::calibration::Calibration,
    ) {
        for (id, fit) in &calibration.wheels {
            let wheel = robot.components.wheels.entry(id.clone()).or_default();
            wheel.foam_grip_scale = fit.foam_grip_scale.or(wheel.foam_grip_scale);
            wheel.roller_resistance_coeff = fit
                .roller_resistance_coeff
                .or(wheel.roller_resistance_coeff);
            wheel.rolling_resistance_coeff = fit
                .rolling_resistance_coeff
                .or(wheel.rolling_resistance_coeff);
        }
    }
    pub(crate) fn perturb(
        robot: &mut crate::SimRobotSpec,
        sample: crate::components::Perturbation,
    ) {
        let ids: std::collections::BTreeSet<_> = robot
            .bodies
            .iter()
            .flat_map(|body| body.wheel_contacts())
            .map(|(id, ..)| id)
            .collect();
        for id in ids {
            let wheel = robot.components.wheels.entry(id).or_default();
            wheel.foam_grip_scale = Some(wheel.foam_grip_scale.unwrap_or(1.) * sample.grip_scale);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSize {
    pub sku: &'static str,
    pub kind: WheelSurfaceKind,
    pub radius_m: f64,
    pub mass_kg: f64,
}

impl WheelSize {
    const fn new(sku: &'static str, kind: WheelSurfaceKind, inches: f64, mass_kg: f64) -> Self {
        Self {
            sku,
            kind,
            radius_m: inches * INCH_M / 2.,
            mass_kg,
        }
    }

    const fn table<const N: usize>(
        kind: WheelSurfaceKind,
        rows: [(&'static str, f64, f64); N],
    ) -> [Self; N] {
        let mut sizes = [Self::new("", kind, 0., 0.); N];
        let mut index = 0;
        while index < N {
            let (sku, inches, mass_kg) = rows[index];
            sizes[index] = Self::new(sku, kind, inches, mass_kg);
            index += 1;
        }
        sizes
    }

    pub fn by_sku(sku: &str) -> Option<Self> {
        let sku = crate::engineering::WHEEL_ALIASES
            .iter()
            .find(|[alias, _]| *alias == sku)
            .map_or(sku, |[_, product]| *product);
        omni::SIZES
            .iter()
            .chain(traction::SIZES)
            .find(|s| s.sku == sku)
            .copied()
    }

    pub fn nominal(kind: WheelSurfaceKind, radius_m: f64) -> Option<Self> {
        sizes(kind)
            .iter()
            .find(|s| (s.radius_m - radius_m).abs() < 1e-9)
            .copied()
    }
}

fn sizes(kind: WheelSurfaceKind) -> &'static [WheelSize] {
    match kind {
        WheelSurfaceKind::Omni => omni::SIZES,
        WheelSurfaceKind::Traction => traction::SIZES,
    }
}
