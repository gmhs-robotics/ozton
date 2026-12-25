//! Distance sensor geometry and timestamped observations.

use core::time::Duration;

use crate::{
    geometry::Pose,
    localization::range::{RangeGate, RangeReading, Rejection, Surface},
    units::Vec3,
    uom::{
        ConstZero,
        si::{
            f64::{Angle, Length, Time},
            time::second,
        },
    },
};

pub const MAX_RANGES: usize = 8;

/// Hardware limits and a conservative accuracy envelope supplied by the source.
#[derive(Debug, Clone, Copy)]
pub struct RangeModel {
    pub min_range: Length,
    pub max_range: Length,
    pub accuracy_floor: Length,
    pub accuracy_fraction: f64,
    /// Some sensors report an unavailable confidence sentinel at short range.
    pub short_confidence_sentinel: Option<(Length, f64)>,
}

/// Localization algorithms allowed to consume a particular range source.
/// Relative range feedback remains available regardless of these roles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RangeRoles(u8);

impl RangeRoles {
    pub const NONE: Self = Self(0);
    pub const DSR: Self = Self(1);
    pub const EKF: Self = Self(2);
    pub const MCL: Self = Self(4);
    pub const FILTERS: Self = Self::EKF.union(Self::MCL);
    pub const ALL: Self = Self::DSR.union(Self::FILTERS);

    #[must_use]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    pub const fn contains(self, role: Self) -> bool {
        self.0 & role.0 == role.0
    }
}

impl Default for RangeRoles {
    fn default() -> Self {
        Self::ALL
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RangeSensorConfig {
    pub mount: Pose,
    /// Beam height in the same chassis frame as the planar mount.
    pub mount_height: Length,
    pub gate: RangeGate,
    pub model: Option<RangeModel>,
    pub bias: Length,
    pub sigma: Length,
    pub surface: Option<usize>,
    /// Eligible map surfaces, e.g. walls reaching this sensor's mounting height.
    pub surface_mask: u128,
    pub roles: RangeRoles,
}

impl RangeSensorConfig {
    /// Generic acceptance gates, no bias, and 25 mm observation noise.
    pub const fn new(mount: Pose) -> Self {
        Self {
            mount,
            mount_height: Length::ZERO,
            gate: RangeGate::DEFAULT,
            model: None,
            bias: Length::ZERO,
            sigma: crate::qty!(0.025 m),
            surface: None,
            surface_mask: u128::MAX,
            roles: RangeRoles::ALL,
        }
    }

    /// Configure a horizontal beam from its chassis position and bearing.
    pub const fn at_mount((position, bearing): (Vec3<Length>, Angle)) -> Self {
        Self {
            mount_height: position.up,
            ..Self::new(Pose::new(
                crate::geometry::point(position.right, position.forward),
                bearing,
            ))
        }
    }

    /// Restrict localization use without disabling relative range feedback.
    #[must_use]
    pub const fn with_roles(mut self, roles: RangeRoles) -> Self {
        self.roles = roles;
        self
    }

    pub fn valid(self, map: &[Surface]) -> bool {
        self.mount.is_finite()
            && self.mount_height.value.is_finite()
            && self.model.is_none_or(|model| {
                model.min_range.value.is_finite()
                    && model.max_range.value.is_finite()
                    && model.min_range.value >= 0.0
                    && model.min_range < model.max_range
                    && model.accuracy_floor.value.is_finite()
                    && model.accuracy_floor.value >= 0.0
                    && model.accuracy_fraction.is_finite()
                    && model.accuracy_fraction >= 0.0
            })
            && self.gate.is_valid()
            && self.effective_gate().is_valid()
            && self.bias.value.is_finite()
            && self.sigma.value.is_finite()
            && self.sigma.value > 0.0
            && self.surface.is_none_or(|index| index < map.len())
    }

    /// Intersect explicit surface selection with the surveyed horizontal beam
    /// height. Bits beyond the actual map are removed as well.
    pub fn with_visible_surfaces(mut self, map: &[Surface]) -> Self {
        let visible = map
            .iter()
            .take(128)
            .enumerate()
            .fold(0u128, |mask, (index, face)| {
                mask | (u128::from(face.visible_at(self.mount_height)) << index)
            });
        self.surface_mask &= visible;
        self
    }

    /// Apply the physical sensor limits even if the application supplies
    /// a wider acceptance gate.
    pub fn effective_gate(self) -> RangeGate {
        let mut gate = self.gate;
        let Some(model) = self.model else { return gate };
        gate.min_range = if gate.min_range < model.min_range {
            model.min_range
        } else {
            gate.min_range
        };
        gate.max_range = if gate.max_range > model.max_range {
            model.max_range
        } else {
            gate.max_range
        };
        gate
    }

    /// Limit the trusted range using the configured sensor's accuracy model.
    /// The existing gate can be stricter. Returns false if the model is absent
    /// or the budget cannot be met.
    pub fn limit_accuracy(&mut self, maximum_error: Length) -> bool {
        let Some(model) = self.model else {
            return false;
        };
        if !maximum_error.value.is_finite() || maximum_error < model.accuracy_floor {
            return false;
        }
        if model.accuracy_fraction == 0.0 {
            return true;
        }
        let maximum = crate::qty!((maximum_error.value / model.accuracy_fraction) m);
        let mut gate = self.effective_gate();
        gate.max_range = if gate.max_range > maximum {
            maximum
        } else {
            gate.max_range
        };
        if !gate.is_valid() {
            return false;
        }
        self.gate = gate;
        true
    }

    /// Effective range standard deviation used as a conservative engineering
    /// noise model, not a manufacturer-specified statistical confidence bound.
    pub fn range_sigma(self, distance: Length) -> f64 {
        let hardware_sigma = self.model.map_or(0.0, |model| {
            model
                .accuracy_floor
                .value
                .max(model.accuracy_fraction * distance.value)
        });
        self.sigma.value.max(hardware_sigma)
    }

    /// Use the farther of the measured and associated modeled distances,
    /// then project range uncertainty onto the surface normal.
    pub fn constraint_sigma(
        self,
        constraint: crate::localization::range::Constraint,
        distance: f64,
    ) -> f64 {
        self.range_sigma(crate::qty!((distance.max(constraint.hit.distance)) m))
            * constraint.hit.incidence.abs()
    }

    /// Validate raw hardware range before applying the configured bias.
    pub fn sample_gate(self, sample: RangeObservation) -> Result<RangeGate, Rejection> {
        if sample.occluded {
            return Err(Rejection::Occluded);
        }
        let mut gate = self.effective_gate();
        if let Some(model) = self.model {
            if !(model.min_range..=model.max_range).contains(&sample.distance) {
                return Err(Rejection::OutOfRange);
            }
            if let Some((distance, confidence)) = model.short_confidence_sentinel
                && sample.distance <= distance
                && (sample.confidence - confidence).abs() < 1e-6
            {
                gate.min_confidence = 0.0;
            }
        }
        Ok(gate)
    }

    /// A sensor-quality check for relative alignment. Pose association and
    /// innovation limits apply separately to localization corrections.
    pub fn relative_distance(
        self,
        sample: RangeObservation,
        now: Duration,
    ) -> Result<Length, Rejection> {
        let age = now.checked_sub(sample.timestamp).ok_or(Rejection::Stale)?;
        let reading = self.reading(sample, Time::new::<second>(age.as_secs_f64()));
        reading.validate(self.sample_gate(sample)?)?;
        Ok(reading.distance)
    }

    pub fn reading(self, sample: RangeObservation, age: Time) -> RangeReading {
        RangeReading {
            distance: sample.distance - self.bias,
            confidence: sample.confidence,
            age,
            occluded: sample.occluded,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RangeObservation {
    pub timestamp: Duration,
    pub distance: Length,
    pub confidence: f64,
    pub occluded: bool,
}
