use std::collections::{BTreeMap, HashSet};

use rapier3d_f64::{
    parry::{
        bounding_volume::BoundingVolume, partitioning::Bvh, query,
        utils::hashset::HashSet as PairSet,
    },
    prelude::*,
};

use crate::{ColliderShape, ColliderSpec, ColliderSurface, ConnectionKind, SimRobotSpec};

struct GearSeat<'a> {
    body: &'a str,
    occurrence: &'a [String],
}

impl GearSeat<'_> {
    fn matches(&self, body: &str, part: &ColliderSpec) -> bool {
        // Older CAD proxies and unbound compound shafts can lack a part ID.
        self.body == body
            && matches!(part.shape, ColliderShape::Cylinder { .. })
            && part.surface == ColliderSurface::Standard
            && (self.occurrence.is_empty()
                || part.occurrence.is_empty()
                || self.occurrence == part.occurrence)
    }
}

#[derive(Default)]
pub(super) struct Fits(PairSet<(ColliderHandle, ColliderHandle)>);
impl Fits {
    pub fn contains(&self, a: ColliderHandle, b: ColliderHandle) -> bool {
        self.0.contains(&(a, b))
    }
    pub fn build(
        sim: &PhysicsWorld,
        robot: &SimRobotSpec,
        links: &BTreeMap<String, RigidBodyHandle>,
        installed: &[(ColliderHandle, usize, usize)],
    ) -> Self {
        let mut fits = Self::default();
        let Some(cad) = &robot.cad else {
            return fits;
        };
        let meshes: Vec<_> = robot
            .connections
            .iter()
            .filter(|c| matches!(c.kind, ConnectionKind::GearRelation { .. }))
            .filter_map(|c| {
                let joint = |id: &str| robot.joints.iter().position(|j| j.id == id);
                let a = joint(&c.joint_a)?;
                let b = joint(&c.joint_b)?;
                // A recovered chain supersedes the CAD ratio mate.
                if cad
                    .chain_runs
                    .iter()
                    .any(|r| r.joints == [a, b] || r.joints == [b, a])
                {
                    return None;
                }
                Some([a, b].map(|index| {
                    let j = &robot.joints[index];
                    let gear = robot
                        .components
                        .gears
                        .values()
                        .find(|g| g.joint_id == j.id && g.meshes.contains(&c.id));
                    GearSeat {
                        body: &j.child_body,
                        occurrence: gear.map_or(&[], |g| g.occurrence.as_slice()),
                    }
                }))
            })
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
        // Use Parry's self-overlap traversal in the authored assembly pose,
        // before applying the requested starting angles or advancing Rapier.
        let boxes = installed.iter().enumerate().map(|(i, &(h, _, _))| {
            (
                i,
                sim.colliders[h]
                    .compute_aabb()
                    .loosened(super::CONTACT_TOLERANCE_M),
            )
        });
        let tree = Bvh::from_iter(Default::default(), boxes);
        let mut seats = BTreeMap::<_, Vec<_>>::new();
        tree.traverse_bvtt_single_tree::<false>(&mut Default::default(), &mut |left, right| {
            let (a, i, u) = installed[left as usize];
            let (b, j, v) = installed[right as usize];
            if i == j {
                return;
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
                    return;
                }
                if mounted && !first.is_empty() && !second.is_empty() {
                    seats.entry(second).or_default().push(a);
                    seats.entry(first).or_default().push(b);
                }
                let meshing = meshes.iter().any(|[a, b]| {
                    (a.matches(l, &m.colliders[u]) && b.matches(r, &n.colliders[v]))
                        || (b.matches(l, &m.colliders[u]) && a.matches(r, &n.colliders[v]))
                });
                if !mounted
                    && !meshing
                    && !manual.contains(&(first, second))
                    && !manual.contains(&(second, first))
                {
                    return;
                }
                fits.0.extend([(a, b), (b, a)]);
            }
        });
        // A bearing hole can span multiple convex sections. Only extend
        // the fit from a proven coaxial collider to the other sections of
        // its mate. Off-axis features can still stop each other.
        for &(handle, i, j) in installed {
            let part = robot.bodies[i].colliders[j].occurrence.as_slice();
            if let Some(handles) = seats.get(part) {
                for &seat in handles {
                    fits.0.extend([(seat, handle), (handle, seat)]);
                }
            }
        }
        fits
    }
}
