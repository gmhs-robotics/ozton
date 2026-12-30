//! Conservative swept bounds in drivetrain coordinates.
use std::{
    collections::{BTreeMap, VecDeque},
    f64::consts::TAU,
};

use glam::{DQuat, DVec3};
use ozton_robot_model::{components::mechanical::cable::route::connector, JointKind, SimRobotSpec};

use super::envelope::{Envelope, Travel};

pub(super) struct Motions<'a> {
    grounded: BTreeMap<&'a str, Option<(&'a str, Travel)>>,
    names: BTreeMap<&'a str, &'a str>,
}

impl<'a> Motions<'a> {
    pub fn new(spec: &'a SimRobotSpec) -> Self {
        let mut graph = BTreeMap::<&str, Vec<(&str, Travel)>>::new();
        let mut connect = |parent, child, travel: Travel| {
            graph.entry(parent).or_default().push((child, travel));
            graph
                .entry(child)
                .or_default()
                .push((parent, travel.reversed()));
        };
        let bodies: BTreeMap<_, _> = spec.bodies.iter().map(|b| (b.id.as_str(), b)).collect();
        for joint in &spec.joints {
            let Some(parent) = bodies.get(joint.parent_body.as_str()) else {
                continue;
            };
            let rest = DQuat::from_array(parent.initial_quat_xyzw);
            let center = DVec3::from_array(parent.initial_pos_local_m)
                + rest * DVec3::from_array(joint.parent_anchor_m);
            let JointKind::Revolute { axis, limits_rad } = joint.kind;
            let Some(axis) = (rest * DVec3::from_array(axis)).try_normalize() else {
                continue;
            };
            let [lo, hi] = limits_rad.unwrap_or([0., TAU]);
            if center.is_finite() && lo.is_finite() && hi.is_finite() && lo <= hi {
                connect(
                    &joint.parent_body,
                    &joint.child_body,
                    Travel::Pivot {
                        center,
                        axis,
                        range: [lo.min(0.), hi.max(0.)],
                    },
                );
            }
        }
        for (id, slide) in &spec.components.slides {
            let (Ok(lower), Ok(upper), Ok(pin), Ok([lo, hi])) = (
                connector(spec, &slide.lower),
                connector(spec, &slide.upper),
                connector(spec, &slide.carriage),
                spec.slide_limits(id),
            ) else {
                continue;
            };
            let parent = bodies[lower.body_id.as_str()];
            let direction = DQuat::from_array(parent.initial_quat_xyzw)
                * (DVec3::from_array(upper.position_body_m)
                    - DVec3::from_array(lower.position_body_m));
            if let Some(axis) = direction.try_normalize() {
                connect(
                    &lower.body_id,
                    &pin.body_id,
                    Travel::Slide {
                        axis,
                        range: [lo.min(0.), hi.max(0.)],
                    },
                );
            }
        }

        let mut grounded: BTreeMap<_, _> = bodies
            .values()
            .filter(|b| b.is_chassis)
            .map(|b| (b.id.as_str(), None))
            .collect();
        let mut queue: VecDeque<_> = grounded.keys().copied().collect();
        while let Some(parent) = queue.pop_front() {
            for &(child, travel) in graph.get(parent).into_iter().flatten() {
                if let std::collections::btree_map::Entry::Vacant(entry) = grounded.entry(child) {
                    entry.insert(Some((parent, travel)));
                    queue.push_back(child);
                }
            }
        }
        let names = bodies
            .into_iter()
            .map(|(id, body)| (id, body.name.as_str()))
            .collect();
        Self { grounded, names }
    }

    pub fn sweep(&self, mut bounds: Envelope, mut body: &'a str) -> Result<Envelope, String> {
        loop {
            match self.grounded.get(body) {
                Some(Some((parent, travel))) => {
                    bounds = travel.sweep(bounds);
                    body = parent;
                }
                Some(None) => return Ok(bounds),
                None => {
                    return Err(format!(
                        "AprilTag clearance cannot be checked for {}. Configure its joint or linear guide with measured travel.",
                        self.names.get(body).copied().unwrap_or(body)
                    ));
                }
            }
        }
    }
}
