//! Ray casting and distance-sensor resets against known field surfaces.

use glam::DVec2;
use uom::{
    ConstZero,
    si::f64::{Length, Time},
};

use crate::geometry::Pose;

/// A finite reflecting face along an XY segment, with constant vertical extent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Surface {
    pub start: DVec2,
    pub end: DVec2,
    pub height: Length,
    pub base_height: Length,
}

impl Surface {
    /// A continuous face extending from the floor to the specified height.
    pub const fn new(start: DVec2, end: DVec2, height: Length) -> Self {
        Self {
            start,
            end,
            height,
            base_height: Length::ZERO,
        }
    }

    /// Raise the entire face without changing its height (e.g. an elevated fixture).
    pub const fn with_base_height(mut self, base_height: Length) -> Self {
        self.base_height = base_height;
        self
    }

    pub fn visible_at(self, height: Length) -> bool {
        (self.base_height..self.base_height + self.height).contains(&height)
    }

    pub fn is_valid(self) -> bool {
        self.start.is_finite()
            && self.end.is_finite()
            && self.start.distance_squared(self.end) > 1e-12
            && self.height.value.is_finite()
            && self.height.value > 0.0
            && self.base_height.value.is_finite()
            && self.base_height.value >= 0.0
            && (self.base_height + self.height).value.is_finite()
    }
}

/// A sensor pose in the robot frame, with X right and Y forward.
pub type Mount = Pose;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Hit {
    pub surface: usize,
    pub distance: f64,
    pub edge_distance: f64,
    pub normal: DVec2,
    pub incidence: f64,
}

mod cast {
    //! Full ray hits for distance-reset geometry.

    use glam::DVec2;

    use super::{Hit, Surface, prepared::masked_indices};
    use crate::geometry::{Pose, direction, rotation};

    pub fn cast(pose: Pose, mount: Pose, surfaces: &[Surface]) -> Option<Hit> {
        cast_inner(pose, mount, surfaces, 0..surfaces.len())
    }

    /// Casts against eligible surfaces among the first 128 map entries. Hit indices
    /// always refer to the original map, including when nearer surfaces are masked.
    pub fn cast_masked(pose: Pose, mount: Pose, surfaces: &[Surface], mask: u128) -> Option<Hit> {
        cast_inner(
            pose,
            mount,
            surfaces,
            masked_indices(mask).take_while(|&index| index < surfaces.len()),
        )
    }

    fn cast_inner(
        pose: Pose,
        mount: Pose,
        surfaces: &[Surface],
        indices: impl Iterator<Item = usize>,
    ) -> Option<Hit> {
        let orientation = rotation(pose.heading);
        let origin = pose.position + orientation.rotate(mount.position);
        let beam = orientation.rotate(direction(mount.heading));
        let mut nearest = None;
        let mut nearest_distance = f64::INFINITY;
        for index in indices {
            let surface = &surfaces[index];
            let segment = surface.end - surface.start;
            let length_squared = segment.length_squared();
            let Some((distance, fraction)) =
                intersection(origin, beam, surface.start, segment, length_squared)
            else {
                continue;
            };
            if distance >= nearest_distance {
                continue;
            }
            nearest_distance = distance;
            nearest = Some((index, segment, length_squared, fraction));
        }
        let (surface, segment, length_squared, fraction) = nearest?;
        let length = crate::numeric::sqrt(length_squared);
        let normal = segment.perp() / length;
        Some(Hit {
            surface,
            distance: nearest_distance,
            edge_distance: fraction.min(1.0 - fraction) * length,
            normal,
            incidence: beam.dot(normal),
        })
    }

    fn intersection(
        origin: DVec2,
        beam: DVec2,
        start: DVec2,
        segment: DVec2,
        length_squared: f64,
    ) -> Option<(f64, f64)> {
        let denominator = beam.perp_dot(segment);
        if length_squared <= 1e-12 || denominator * denominator <= length_squared * 1e-18 {
            return None;
        }
        let offset = start - origin;
        let sign = if denominator < 0.0 { -1.0 } else { 1.0 };
        let scale = denominator.abs();
        let fraction = offset.perp_dot(beam) * sign;
        if !(0.0..=scale).contains(&fraction) {
            return None;
        }
        let distance = offset.perp_dot(segment) * sign;
        if distance <= 0.0 || !distance.is_finite() {
            return None;
        }
        let inverse = 1.0 / scale;
        let distance = distance * inverse;
        distance
            .is_finite()
            .then_some((distance, fraction * inverse))
    }
}
mod prepared;

pub use cast::{cast, cast_masked};
pub use prepared::ray_distance;
pub(super) use prepared::{
    DirectedFace, RayFace, directed_ray_distance, prepare_direction, prepare_faces,
    prepared_ray_distance,
};

/// Maximum observation age in seconds and geometry/quality gates for a distance sensor.
#[derive(Debug, Clone, Copy)]
pub struct RangeGate {
    pub min_range: Length,
    pub max_range: Length,
    pub min_confidence: f64,
    pub max_age: Time,
    pub min_incidence: f64,
    pub edge_margin: Length,
}

impl Default for RangeGate {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl RangeGate {
    pub const DEFAULT: Self = Self {
        min_range: crate::qty!(0.05 m),
        max_range: crate::qty!(2.0 m),
        min_confidence: 0.5,
        max_age: Time {
            value: 0.08,
            ..Time::ZERO
        },
        min_incidence: 0.6,
        edge_margin: crate::qty!(0.1 m),
    };

    pub fn is_valid(self) -> bool {
        [
            self.min_range.value,
            self.max_range.value,
            self.min_confidence,
            self.max_age.value,
            self.min_incidence,
            self.edge_margin.value,
        ]
        .iter()
        .all(|value| value.is_finite() && *value >= 0.0)
            && self.min_range < self.max_range
            && self.max_age.value > 0.0
            && self.min_confidence <= 1.0
            && (0.001..=1.0).contains(&self.min_incidence)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum Rejection {
    #[error("missing range reading")]
    Missing,
    #[error("duplicate range reading")]
    Duplicate,
    #[error("range sensor is occluded")]
    Occluded,
    #[error("distance outside the accepted range")]
    OutOfRange,
    #[error("range confidence below threshold")]
    LowConfidence,
    #[error("stale range reading")]
    Stale,
    #[error("no surface in sensor range")]
    NoSurface,
    #[error("unexpected surface")]
    WrongSurface,
    #[error("measurement near a surface edge")]
    NearEdge,
    #[error("grazing incidence")]
    Grazing,
    #[error("range uncertainty too high")]
    Uncertain,
}

#[derive(Debug, Clone, Copy)]
pub struct RangeReading {
    pub distance: Length,
    pub confidence: f64,
    pub age: Time,
    pub occluded: bool,
}

impl RangeReading {
    pub fn validate(self, gate: RangeGate) -> Result<(), Rejection> {
        if self.occluded {
            return Err(Rejection::Occluded);
        }
        if !gate.is_valid() || !(gate.min_range..=gate.max_range).contains(&self.distance) {
            return Err(Rejection::OutOfRange);
        }
        if !(gate.min_confidence..=1.0).contains(&self.confidence) {
            return Err(Rejection::LowConfidence);
        }
        if !(0.0..=gate.max_age.value).contains(&self.age.value) {
            return Err(Rejection::Stale);
        }
        Ok(())
    }
}

/// A scalar position constraint n·Δp = displacement, without an invented tangential measurement.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Constraint {
    pub hit: Hit,
    pub residual: f64,
    pub displacement: f64,
}

pub fn constrain(
    pose: Pose,
    mount: Pose,
    reading: RangeReading,
    gate: RangeGate,
    surfaces: &[Surface],
    expected_surface: Option<usize>,
) -> Result<Constraint, Rejection> {
    reading.validate(gate)?;
    let hit = cast(pose, mount, surfaces).ok_or(Rejection::NoSurface)?;
    constrain_hit(hit, reading, gate, surfaces[hit.surface], expected_surface)
}

/// Validates a range against the nearest eligible surface with one ray cast.
pub fn constrain_masked(
    pose: Pose,
    mount: Pose,
    reading: RangeReading,
    gate: RangeGate,
    surfaces: &[Surface],
    expected_surface: Option<usize>,
    mask: u128,
) -> Result<Constraint, Rejection> {
    reading.validate(gate)?;
    let hit = cast_masked(pose, mount, surfaces, mask).ok_or(Rejection::NoSurface)?;
    constrain_hit(hit, reading, gate, surfaces[hit.surface], expected_surface)
}

fn constrain_hit(
    hit: Hit,
    reading: RangeReading,
    gate: RangeGate,
    surface: Surface,
    expected_surface: Option<usize>,
) -> Result<Constraint, Rejection> {
    if !(gate.min_range.value..=gate.max_range.value).contains(&hit.distance) {
        return Err(Rejection::NoSurface);
    }
    if expected_surface.is_some_and(|expected| expected != hit.surface) {
        return Err(Rejection::WrongSurface);
    }
    // Keep the full configured margin on long walls, but do not make
    // short landmark faces geometrically impossible to observe.
    let edge_margin = gate
        .edge_margin
        .value
        .min((surface.end - surface.start).length() * 0.125);
    if hit.edge_distance < edge_margin {
        return Err(Rejection::NearEdge);
    }
    if hit.incidence.abs() < gate.min_incidence {
        return Err(Rejection::Grazing);
    }
    let residual = reading.distance.value - hit.distance;
    let edge_reserve = hit.edge_distance - edge_margin;
    let transverse_variance = (1.0 - hit.incidence * hit.incidence).max(0.0);
    if edge_reserve * edge_reserve < residual * residual * transverse_variance {
        return Err(Rejection::NearEdge);
    }
    Ok(Constraint {
        hit,
        residual,
        displacement: -residual * hit.incidence,
    })
}

/// Uses a second constraint only when it independently observes the other planar axis.
pub fn reset_translation(first: Constraint, second: Option<Constraint>) -> DVec2 {
    let normal = first.hit.normal;
    if let Some(second) = second {
        let other = second.hit.normal;
        let determinant = normal.perp_dot(other);
        if determinant.abs() >= 0.5 {
            return (normal.perp() * second.displacement - other.perp() * first.displacement)
                / determinant;
        }
    }
    normal * first.displacement
}

/// Weighted translation fit over every eligible beam. Rejects contradictory beams,
/// rather than selecting whichever sensor happens to appear first. Noise is in metres
/// along the wall normal. Rank one preserves the unobserved tangent exactly.
pub fn fit_translation(constraints: &[(Constraint, f64)]) -> Option<(DVec2, u8)> {
    fit_details(constraints).map(|fit| (fit.change, fit.axes))
}

/// Translation fit with its actual observable direction and inlier mask.
#[derive(Debug, Clone, Copy)]
pub struct TranslationFit {
    pub change: DVec2,
    pub axes: u8,
    pub normal: Option<DVec2>,
    pub mask: u8,
}

/// Prefer all observations; if they contradict, accept a unique coherent
/// leave-one-out set of at least two beams. Ambiguous exclusions are rejected.
pub fn fit_consensus(constraints: &[(Constraint, f64)]) -> Option<TranslationFit> {
    if constraints.is_empty() || constraints.len() > 8 {
        return None;
    }
    let mask = ((1u16 << constraints.len()) - 1) as u8;
    if let Some(mut fit) = fit_details(constraints) {
        fit.mask = mask;
        return Some(fit);
    }
    if constraints.len() < 3 {
        return None;
    }
    let mut selected = None;
    let mut subset = [(Constraint::default(), 0.0); 8];
    for excluded in 0..constraints.len() {
        let mut count = 0;
        for (index, &constraint) in constraints.iter().enumerate() {
            if index != excluded {
                subset[count] = constraint;
                count += 1;
            }
        }
        if let Some(mut fit) = fit_details(&subset[..count]) {
            if selected.is_some() {
                return None;
            }
            fit.mask = mask & !(1 << excluded);
            selected = Some(fit);
        }
    }
    selected
}

fn fit_details(constraints: &[(Constraint, f64)]) -> Option<TranslationFit> {
    let mut xx = 0.0;
    let mut xy = 0.0;
    let mut yy = 0.0;
    let mut rhs = DVec2::ZERO;
    for &(constraint, sigma) in constraints {
        if !sigma.is_finite() || sigma <= 0.0 || !constraint.displacement.is_finite() {
            return None;
        }
        let n = constraint.hit.normal;
        if !n.is_finite() || (n.length_squared() - 1.0).abs() > 1e-6 {
            return None;
        }
        let w = 1.0 / (sigma * sigma);
        xx += w * n.x * n.x;
        xy += w * n.x * n.y;
        yy += w * n.y * n.y;
        rhs += w * n * constraint.displacement;
    }
    let trace = xx + yy;
    if !trace.is_finite() || trace <= 0.0 {
        return None;
    }
    let determinant = xx * yy - xy * xy;
    let (change, axes, normal) = if determinant > 0.05 * trace * trace {
        (
            DVec2::new(yy * rhs.x - xy * rhs.y, xx * rhs.y - xy * rhs.x) / determinant,
            2,
            None,
        )
    } else {
        // Largest eigenvalue of the symmetric 2x2 normal matrix. Select
        // the better-conditioned eigenvector without atan2 or sin/cos.
        let eigenvalue = 0.5 * (trace + libm::hypot(xx - yy, 2.0 * xy));
        let vector = if xx >= yy {
            DVec2::new(eigenvalue - yy, xy)
        } else {
            DVec2::new(xy, eigenvalue - xx)
        };
        let n = vector.normalize();
        (n * (rhs.dot(n) / eigenvalue), 1, Some(n))
    };
    if !change.is_finite() {
        return None;
    }
    // Chi-square goodness of fit at 99% confidence, accounting for
    // the degrees of freedom spent estimating the observable axes.
    const CHI_SQUARE_99: [f64; 8] = [0.0, 6.635, 9.210, 11.345, 13.277, 15.086, 16.812, 18.475];
    let chi_square: f64 = constraints
        .iter()
        .map(|(c, sigma)| {
            let normalized = (c.hit.normal.dot(change) - c.displacement) / sigma;
            normalized * normalized
        })
        .sum();
    let degrees_of_freedom = constraints.len().saturating_sub(axes as usize);
    if degrees_of_freedom > 0
        && (degrees_of_freedom >= CHI_SQUARE_99.len()
            || chi_square > CHI_SQUARE_99[degrees_of_freedom])
    {
        return None;
    }
    Some(TranslationFit {
        change,
        axes,
        normal,
        mask: 0,
    })
}
