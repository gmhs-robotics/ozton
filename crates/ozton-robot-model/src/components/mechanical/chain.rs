//! Positive drive through an uncrossed chain. Slack is measured at the driven shaft.
use serde::{Deserialize, Serialize};

use crate::{RobotCadBundle, ShaftCoupling, SimRobotSpec};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chain {
    pub slack_rad: f64,
}
impl Chain {
    pub(crate) fn install(robot: &mut SimRobotSpec, bundle: &RobotCadBundle, runs: Vec<Run>) {
        let Some(cad) = &mut robot.cad else { return };
        for run in runs {
            let [joint_a, joint_b] = run.joints;
            let [first, second] = run.joints.map(|index| &robot.joints[index].id);
            let ratio = run.signs[0] * run.signs[1];
            let matches = |coupling: &ShaftCoupling| {
                [coupling.joint_a, coupling.joint_b] == run.joints
                    || [coupling.joint_b, coupling.joint_a] == run.joints
            };
            let mut slack = None;
            // A disabled mate or custom ratio keeps the original CAD colliders.
            let disabled = bundle.constraints.gear_relations.iter().any(|relation| {
                if (&relation.joint_a == first && &relation.joint_b == second)
                    || (&relation.joint_a == second && &relation.joint_b == first)
                {
                    slack = slack.or(robot.components.chains.get(&relation.id));
                    return bundle
                        .overrides
                        .gear_relations
                        .get(&relation.id)
                        .is_some_and(|value| value.disabled);
                }
                false
            });
            if disabled
                || robot.couplings.iter().any(|coupling| {
                    matches(coupling) && (coupling.ratio - ratio).abs() > f64::EPSILON
                })
            {
                continue;
            }
            let radius = f64::from(run.drive.travel_per_rad());
            let efficiency = robot
                .couplings
                .iter()
                .find(|c| matches(c))
                .map_or(1., |c| c.efficiency);
            robot.couplings.retain(|coupling| !matches(coupling));
            robot.couplings.push(ShaftCoupling {
                joint_a,
                joint_b,
                ratio,
                efficiency,
                half_gap_rad: slack.map_or_else(
                    || f64::from(run.drive.slack()) / radius,
                    |chain| chain.half_gap(),
                ),
                tension_radius_m: Some(radius),
            });
            cad.chain_runs.push(run);
        }
    }
    pub fn half_gap(self) -> f64 {
        self.slack_rad * 0.5
    }
}

use glam::Vec3;

mod cad;
mod catenary {
    //! Uniform hanging span in the plane of the chain. Sample by arc length so
    //! link spacing stays uniform on inclined as well as horizontal drives.
    use glam::Vec3;

    pub(super) struct Span {
        delta: Vec3,
        curve: Option<Curve>,
    }

    struct Curve {
        right: Vec3,
        up: Vec3,
        length: f64,
        a: f64,
        start: f64,
        origin: f64,
    }

    impl Span {
        pub fn new(delta: Vec3, length: f32, gravity: Vec3) -> Self {
            Self {
                delta,
                curve: Curve::fit(delta, length, gravity),
            }
        }

        pub fn at(&self, fraction: f32) -> Vec3 {
            let Some(c) = &self.curve else {
                return self.delta * fraction;
            };
            let s = c.start + f64::from(fraction) * c.length;
            let x = c.a * (libm::asinh(s / c.a) - c.origin);
            let y = libm::hypot(s, c.a) - libm::hypot(c.start, c.a);
            c.right * x as f32 + c.up * y as f32
        }
    }

    impl Curve {
        fn fit(delta: Vec3, length: f32, gravity: Vec3) -> Option<Self> {
            if length <= delta.length() {
                return None;
            }
            // Near vertical, the rise can differ from the full length by less
            // than one f32 ULP. Keep the projection and inverse hyperbolics in f64.
            let up = (-gravity.as_dvec3()).try_normalize()?;
            let delta = delta.as_dvec3();
            let length = f64::from(length);
            let rise = delta.dot(up);
            let horizontal = delta - rise * up;
            let width = horizontal.length();
            if rise.abs() >= length || width < length * f64::from(f32::EPSILON.sqrt()) {
                return None;
            }
            // Solve sinh(u)/u = sqrt(L² - rise²)/width for u = width/(2a).
            let ratio = (length * length - rise * rise).sqrt() / width;
            let (mut low, mut high) = (0.0, 1.0_f64);
            while libm::sinh(high) < ratio * high {
                high *= 2.;
            }
            for _ in 0..f32::MANTISSA_DIGITS {
                let mid = (low + high) * 0.5;
                if libm::sinh(mid) < ratio * mid {
                    low = mid
                } else {
                    high = mid
                }
            }
            let a = width / (2. * high);
            let origin = libm::atanh(rise / length) - high;
            Some(Self {
                right: horizontal.normalize().as_vec3(),
                up: up.as_vec3(),
                length,
                a,
                start: a * libm::sinh(origin),
                origin,
            })
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn inclined_span_conserves_length_and_follows_gravity() {
            let delta = Vec3::new(0.04, 0., 0.10);
            let span = Span::new(delta, 0.112, Vec3::NEG_Z);
            assert!(span.at(1.).distance(delta) < 1e-6);
            assert!(span.at(0.5).z < delta.z * 0.5);
            let length: f32 = (0..1024)
                .map(|i| {
                    span.at(i as f32 / 1024.)
                        .distance(span.at((i + 1) as f32 / 1024.))
                })
                .sum();
            assert!((length - 0.112).abs() < 1e-6, "{length}");
            for gravity in [Vec3::ZERO, delta] {
                assert_eq!(Span::new(delta, 0.112, gravity).at(0.5), delta * 0.5);
            }
            assert_eq!(
                Span::new(delta, delta.length(), Vec3::NEG_Z).at(0.5),
                delta * 0.5
            );
        }
    }
}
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

impl Chain {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        _robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, chain) in profiles {
            if !chain.slack_rad.is_finite() || chain.slack_rad < 0. {
                return Err(format!("invalid slack on chain {id}").into());
            }
        }
        Ok(())
    }
}
