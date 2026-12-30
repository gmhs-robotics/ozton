//! Estimate fastener exposure using the actual contact proxies in each rigid body.
//! This is an opt-in approximation. A narrow object can still enter diagonally.
use std::collections::{BTreeSet, HashMap};

use ozton_rigid_body::{HullCache, pose};
use rapier3d_f64::{
    parry::bounding_volume::Aabb,
    prelude::{Ray, SharedShape, Vector},
};

use super::{BodySpec, ColliderSurface, RobotCadBundle, parts::Part};
#[cfg(test)]
mod tests;

fn fastener(label: &str) -> bool {
    // CAD leaf names often end in a numeric SKU and instance index. Require
    // the final noun, so a nut retainer or screw mount isn't treated as hardware.
    let name = label.rsplit(" / ").next().unwrap_or_default();
    let noun = name
        .split(|c: char| !c.is_ascii_alphanumeric())
        .rfind(|word| word.bytes().any(|c| c.is_ascii_alphabetic()));
    noun.is_some_and(|word| {
        matches!(
            word.to_ascii_lowercase().as_str(),
            "screw" | "bolt" | "nut" | "locknut" | "washer"
        )
    })
}

pub(super) fn filter(
    bodies: &mut [BodySpec],
    parts: &[Part<'_>],
    bundle: &RobotCadBundle,
    hulls: &mut HullCache,
) -> BTreeSet<Vec<String>> {
    let mut candidates = HashMap::new();
    for part in parts {
        let eligible = fastener(part.label) && !part.path.is_empty();
        candidates
            .entry(part.path.as_slice())
            .and_modify(|keep| *keep &= eligible)
            .or_insert(eligible);
    }
    let ov = &bundle.overrides;
    let cad = &bundle.constraints;
    for path in ov
        .custom_parts
        .iter()
        .chain(ov.contact_materials.iter().map(|m| &m.occurrence))
        .chain(ov.components.polycarbonates.values().map(|p| &p.occurrence))
        .chain(cad.motors.iter().map(|m| &m.occurrence))
        .chain(cad.sensors.iter().map(|s| &s.occurrence))
        .chain(cad.wheels.iter().map(|w| &w.occurrence))
        .chain(cad.gears.iter().map(|g| &g.occurrence))
        .chain(cad.detected_brain.iter().map(|b| &b.occurrence))
        .chain(cad.detected_battery.iter().map(|b| &b.occurrence))
    {
        candidates.remove(path.as_slice());
    }
    let mut skipped = BTreeSet::new();
    for body in bodies {
        let eligible = |path: &[String]| candidates.get(path) == Some(&true);
        if !body.colliders.iter().any(|c| eligible(&c.occurrence)) {
            continue;
        }
        let mut paths = shielded(body, eligible, hulls);
        // A manual enable must not turn a nut into shielding for its neighbors.
        paths.retain(|path| !ov.enabled_collisions.contains(path));
        body.colliders.retain(|c| !paths.contains(&c.occurrence));
        skipped.extend(paths);
    }
    skipped
}

fn shielded(
    body: &BodySpec,
    eligible: impl Fn(&[String]) -> bool,
    hulls: &mut HullCache,
) -> BTreeSet<Vec<String>> {
    let mut structure = Vec::new();
    let mut probes: HashMap<&[String], Vec<Aabb>> = HashMap::new();
    let mut protected = BTreeSet::new();
    for c in &body.colliders {
        let path = c.occurrence.as_slice();
        if c.is_sensor || !matches!(c.surface, ColliderSurface::Standard) {
            protected.insert(path);
            continue;
        }
        let at = pose(c.local_pos_m, c.local_quat_xyzw);
        let Some(builder) = hulls.builder(&c.shape, at) else {
            protected.insert(path);
            continue;
        };
        let collider = builder.build();
        if eligible(path) {
            probes
                .entry(path)
                .or_default()
                .push(collider.compute_aabb());
        } else {
            structure.push((*collider.position(), collider.shared_shape().clone()));
        }
    }
    if structure.is_empty() || probes.is_empty() {
        return BTreeSet::new();
    }
    // Use one acceleration structure per body. Other moving bodies and
    // candidates that could also be removed must never supply the shielding.
    let shell = SharedShape::compound(structure);
    probes
        .into_iter()
        .filter(|(path, bounds)| {
            !protected.contains(path) && bounds.iter().all(|b| enclosed(&shell, b))
        })
        .map(|(path, _)| path.to_vec())
        .collect()
}

fn enclosed(shell: &SharedShape, bounds: &Aabb) -> bool {
    // Test each section separately, starting on its outside faces so an
    // embedded shank cannot hide a protruding screw head.
    [Vector::X, Vector::Y, Vector::Z].into_iter().all(|axis| {
        [axis, -axis].into_iter().all(|dir| {
            let ray = Ray::new(bounds.center() + dir * bounds.half_extents(), dir);
            shell.cast_local_ray(&ray, f64::MAX, true).is_some()
        })
    })
}
