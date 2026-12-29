use std::collections::{BTreeMap, HashSet};

use rapier3d_f64::{
    parry::{bounding_volume::BoundingVolume, query},
    prelude::*,
};

use crate::SimRobotSpec;
#[derive(Default)]
pub(super) struct Fits(HashSet<(ColliderHandle, ColliderHandle)>);
impl Fits {
    pub fn exempt(&mut self, sim: &mut PhysicsWorld, a: ColliderHandle, b: ColliderHandle) {
        let collider = &mut sim.colliders[a];
        collider.set_active_hooks(collider.active_hooks() | ActiveHooks::FILTER_CONTACT_PAIRS);
        self.0.insert((a, b));
        self.0.insert((b, a));
    }
    pub fn contains(&self, a: ColliderHandle, b: ColliderHandle) -> bool {
        self.0.contains(&(a, b))
    }
    pub fn build(
        sim: &mut PhysicsWorld,
        robot: &SimRobotSpec,
        links: &BTreeMap<String, RigidBodyHandle>,
    ) -> Self {
        let mut fits = Self::default();
        if robot.cad.is_none() {
            return fits;
        }
        let child = |id: &str| {
            robot
                .joints
                .iter()
                .find(|j| j.id == id)
                .map(|j| j.child_body.as_str())
        };
        let coupled: HashSet<_> = robot
            .connections
            .iter()
            .filter_map(|c| Some((child(&c.joint_a)?, child(&c.joint_b)?)))
            .collect();
        let mut axes = BTreeMap::new();
        for j in &robot.joints {
            let p = sim.bodies[links[&j.parent_body]].position();
            let crate::JointKind::Revolute { axis, .. } = j.kind;
            axes.insert(
                (j.parent_body.as_str(), j.child_body.as_str()),
                (
                    p.transform_point(j.parent_anchor_m.into()),
                    p.rotation * Vector::from(axis).normalize(),
                ),
            );
        }
        let manual: HashSet<_> = robot
            .components
            .mounting_fits
            .iter()
            .map(|[a, b]| (a.as_slice(), b.as_slice()))
            .collect();
        let mut boxes = Vec::new();
        for (i, link) in robot.bodies.iter().enumerate() {
            let Some(h) = links.get(&link.id) else {
                continue;
            };
            let shapes = link.colliders.iter().enumerate().filter(|(_, c)| {
                !robot
                    .cad
                    .iter()
                    .flat_map(|cad| &cad.chain_runs)
                    .any(|r| r.carrier == link.id && r.occurrence == c.occurrence)
            });
            for ((j, _), &c) in shapes.zip(sim.bodies[*h].colliders()) {
                boxes.push((
                    sim.colliders[c]
                        .compute_aabb()
                        .loosened(super::CONTACT_TOLERANCE_M),
                    c,
                    i,
                    j,
                ));
            }
        }
        boxes.sort_by(|a, b| a.0.mins.x.total_cmp(&b.0.mins.x));
        for (idx, &(bounds, a, i, u)) in boxes.iter().enumerate() {
            for &(other, b, j, v) in &boxes[idx + 1..] {
                if other.mins.x > bounds.maxs.x {
                    break;
                }
                if i == j || !bounds.intersects(&other) {
                    continue;
                }
                let x = &sim.colliders[a];
                let y = &sim.colliders[b];
                if let Ok(Some(c)) = query::contact(
                    x.position(),
                    x.shape(),
                    y.position(),
                    y.shape(),
                    super::CONTACT_TOLERANCE_M,
                ) {
                    let (m, n) = (&robot.bodies[i], &robot.bodies[j]);
                    let (l, r) = (m.id.as_str(), n.id.as_str());
                    let (first, second) = (
                        m.colliders[u].occurrence.as_slice(),
                        n.colliders[v].occurrence.as_slice(),
                    );
                    let mounted = axes.get(&(l, r)).or_else(|| axes.get(&(r, l))).is_some_and(
                        |&(pivot, axis)| {
                            // Convex proxies fill bearing holes. A joint does not exempt the
                            // rest of the two mechanisms from colliding with one another.
                            let on_axis = |shape: &Collider| {
                                let bounds = shape.compute_aabb();
                                let radius = bounds.half_extents().length();
                                let from =
                                    pivot + axis * ((bounds.center() - pivot).dot(axis) - radius);
                                shape.shape().intersects_ray(
                                    shape.position(),
                                    &Ray::new(from, axis),
                                    2. * radius,
                                )
                            };
                            on_axis(x) && on_axis(y)
                        },
                    );
                    // At a coaxial bearing or spacer the hinge already fixes axial
                    // travel. Opposed, coincident end faces would overconstrain
                    // that degree of freedom and accumulate unbounded impulses.
                    if !mounted && c.dist >= -super::CONTACT_TOLERANCE_M {
                        continue;
                    }
                    let meshing =
                        matches!(m.colliders[u].shape, crate::ColliderShape::Cylinder { .. })
                            && matches!(
                                n.colliders[v].shape,
                                crate::ColliderShape::Cylinder { .. }
                            )
                            && (coupled.contains(&(l, r)) || coupled.contains(&(r, l)));
                    if !mounted
                        && !meshing
                        && !manual.contains(&(first, second))
                        && !manual.contains(&(second, first))
                    {
                        continue;
                    }
                    fits.exempt(sim, a, b);
                }
            }
        }
        fits
    }
}
