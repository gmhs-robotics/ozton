//! Positive drive through an uncrossed chain. Slack is measured at the driven shaft.
use serde::{Deserialize, Serialize};

use crate::ConnectionKind;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chain {
    pub slack_rad: f64,
}
impl Chain {
    pub(crate) fn connect(self, ratio: f64) -> ConnectionKind {
        ConnectionKind::Chain {
            ratio_b_per_a: ratio,
            slack_rad: self.slack_rad,
        }
    }
    pub fn half_gap(self) -> f64 {
        self.slack_rad * 0.5
    }
}

use glam::Vec3;

mod cad;
mod catenary;
pub use cad::Run;
mod motion;

pub use motion::Drive;

#[derive(Clone)]
pub struct Route {
    pins: Vec<Vec3>,
    axis: Vec3,
}

impl Route {
    pub fn pins(&self) -> &[Vec3] {
        &self.pins
    }
    pub fn axis(&self) -> Vec3 {
        self.axis
    }

    /// Use the median pin spacing, so stretched facets wrapping the sprockets
    /// don't dominate the free-span pitch.
    pub fn pitch(&self) -> f32 {
        let mut spacings: Vec<_> = self
            .pins
            .iter()
            .zip(self.pins.iter().cycle().skip(1))
            .map(|(a, b)| a.distance(*b))
            .collect();
        spacings.sort_unstable_by(f32::total_cmp);
        spacings[spacings.len() / 2]
    }
}

// Measured on the 276-2172 CAD part. The roller spans the 8 mm gap between
// the inner faces of the plates. Its two rims have smooth radial normals.
pub const BEARING_RADIUS: f32 = 0.003;
pub const OUTER_HALF_WIDTH: f32 = 0.0071;
pub const ROLLER_RADIUS: f32 = 0.0024;
pub const HALF_SPAN: f32 = 0.004;
pub const FIT_TOLERANCE: f32 = 0.00005;

/// Recover the closed chain from triangles crossing the mid-plane. The input
/// pairs each position with its CAD normal. Keep the ordinary CAD renderer for
/// open runs, differently modelled parts, or ambiguous routing.
pub fn recover(
    min: Vec3,
    max: Vec3,
    triangles: impl Iterator<Item = [(Vec3, Vec3); 3]>,
) -> Option<Route> {
    let extent = max - min;
    let axis = (0..3).min_by(|&a, &b| extent[a].total_cmp(&extent[b]))?;
    // 14.2 mm across the outer plates, up to 14.6 mm including pin heads.
    if !(0.0141..=0.0147).contains(&extent[axis]) {
        return None;
    }
    let axial = Vec3::AXES[axis];
    let mid = (min[axis] + max[axis]) * 0.5;
    let mut centers = Vec::<Vec3>::new();
    for triangle in triangles {
        let heights = triangle.map(|(p, _)| p[axis] - mid);
        if heights.iter().all(|&h| h >= 0.) || heights.iter().all(|&h| h <= 0.) {
            continue;
        }
        // Retracting each rim vertex along its normal should give the same
        // pin axis on both sides, independently of tessellation and phase.
        let projected = triangle.map(|(p, n)| p - axial * (p[axis] - mid) - n * ROLLER_RADIUS);
        let center = projected[0];
        if !center.is_finite()
            || (center[axis] - mid).abs() > FIT_TOLERANCE
            || heights
                .iter()
                .any(|h| (h.abs() - HALF_SPAN).abs() > FIT_TOLERANCE)
            || projected
                .iter()
                .any(|p| !p.is_finite() || p.distance(center) > FIT_TOLERANCE)
        {
            return None;
        }
        if !centers.iter().any(|p| p.distance(center) <= FIT_TOLERANCE) {
            centers.push(center);
        }
    }
    let route = closed_route(&centers, axial)?;
    Some(Route {
        pins: route,
        axis: axial,
    })
}

pub fn closed_route(centers: &[Vec3], axial: Vec3) -> Option<Vec<Vec3>> {
    // CAD stretches the nominal 3/8-inch pitch slightly around sprockets.
    // Require two pitch neighbours at every pin and one cycle using all pins.
    const PITCH: f32 = 0.0254 * 3. / 8.;
    let mut route = Vec::with_capacity(centers.len());
    let mut previous = None;
    let mut current = *centers.first()?;
    loop {
        route.push(current);
        let mut neighbors = centers
            .iter()
            .copied()
            .filter(|p| (p.distance(current) - PITCH).abs() <= PITCH * 0.05);
        let a = neighbors.next()?;
        let b = neighbors.next()?;
        if neighbors.next().is_some() {
            return None;
        }
        let next = if previous == Some(a) { b } else { a };
        if next == route[0] {
            break;
        }
        previous = Some(current);
        current = next;
    }
    if route.len() != centers.len() {
        return None;
    }
    // The CAD link's narrow end leads into the next wide fork. Keep its
    // winding independent of which triangle was encountered first.
    let area = route
        .windows(2)
        .map(|w| (w[0] - route[0]).cross(w[1] - route[0]).dot(axial))
        .sum::<f32>();
    if area < 0. {
        route.reverse();
    }
    Some(route)
}
