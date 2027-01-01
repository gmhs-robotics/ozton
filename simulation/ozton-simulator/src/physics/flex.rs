//! A compliant normal and a friction cone at the *compressed* contact radius.
//! Rapier retains the rigid limit at the hub. Treads can be mounted on any link.

mod contact;
use contact::{Patch, compress};
use rapier3d_f64::prelude::*;

use crate::{components::wheel::Tread, protocol::TreadPatch};

#[derive(Default)]
pub(super) struct Treads {
    mounted: Vec<Mounted>,
    contacts: Vec<Patch>,
    indentations: Vec<Indentation>,
}

struct Indentation {
    normal: Vector,
    point: Vector,
    depth: f64,
}

// Tread::response integrates the whole compressed segment across the wheel
// width. Adjacent hulls of one compound can sample that same segment. Keep
// its deepest plane once, preserving contacts on other parts of the rim.
fn distinct_segments(samples: &mut Vec<Indentation>, radius: f64) {
    if samples.len() < 2 {
        return;
    }
    samples.sort_unstable_by(|a, b| b.depth.total_cmp(&a.depth));
    let mut count = 0;
    for i in 0..samples.len() {
        let sample = &samples[i];
        if samples[..count].iter().any(|other| {
            let cosine = other.normal.dot(sample.normal);
            cosine > 0. && radius * (1. - cosine) <= other.depth
        }) {
            continue;
        }
        samples.swap(i, count);
        count += 1;
    }
    samples.truncate(count);
}

struct Mounted {
    collider: ColliderHandle,
    occurrence: Vec<String>,
    tread: Tread,
    wheel: crate::components::wheel::Wheel,
    patches: Vec<(Vector, f64)>,
}

impl Treads {
    pub(super) fn mounted_on(&self, sim: &PhysicsWorld, body: RigidBodyHandle) -> bool {
        self.mounted
            .iter()
            .any(|wheel| sim.colliders[wheel.collider].parent() == Some(body))
    }

    pub fn insert(
        &mut self,
        surface: &mut Collider,
        collider: ColliderHandle,
        occurrence: Vec<String>,
        tread: Tread,
        wheel: crate::components::wheel::Wheel,
    ) {
        super::contact_materials::bind_index(surface, self.mounted.len());
        self.mounted.push(Mounted {
            collider,
            occurrence,
            tread,
            wheel,
            patches: Vec::new(),
        });
    }

    fn index(&self, collider: &Collider) -> Option<usize> {
        if super::contact_materials::is_wheel(collider) {
            return None;
        }
        super::contact_materials::binding_index(collider)
            .filter(|&index| index < self.mounted.len())
    }

    pub fn stroke(&self, col: &Collider, normal: Vector, point: Vector) -> f64 {
        self.index(col).map_or(0., |index| {
            contact_stroke(self.mounted[index].tread, col, normal, point)
        })
    }

    pub fn patches(&self, sim: &PhysicsWorld, body: RigidBodyHandle) -> Vec<TreadPatch> {
        let mut out = Vec::new();
        for m in &self.mounted {
            let c = &sim.colliders[m.collider];
            if c.parent() != Some(body) {
                continue;
            }
            let local = c.position_wrt_parent().unwrap();
            for &(normal, x) in &m.patches {
                let n = sim.bodies[body].rotation().inverse() * normal;
                // Support distance of a cylinder along an oblique contact normal.
                let axis = local.rotation * Vector::Y;
                let support = m.tread.radius * axis.cross(n).length()
                    + 0.5 * m.tread.width * axis.dot(n).abs();
                out.push(TreadPatch {
                    occurrence: m.occurrence.clone(),
                    outward: n.to_array().map(|v| v as f32),
                    plane_m: (n.dot(local.translation) + support - x) as f32,
                    compression_m: x as f32,
                });
            }
        }
        out
    }

    fn prepare(&mut self, sim: &PhysicsWorld, dt: f64) {
        self.contacts.clear();
        for m in &mut self.mounted {
            m.patches.clear();
        }
        for i in 0..self.mounted.len() {
            let h = self.mounted[i].collider;
            let a = &sim.colliders[h];
            for (pair, other, first) in
                super::contact_materials::active_contacts(&sim.narrow_phase, h)
            {
                let j = self.index(&sim.colliders[other]);
                if j.is_some_and(|j| j < i) {
                    continue;
                }
                let b = &sim.colliders[other];
                let a_tread = self.mounted[i].tread;
                let b_tread = j.map(|k| self.mounted[k].tread);
                self.indentations.clear();
                for manifold in pair.solver_manifolds() {
                    let n = if first {
                        manifold.data.normal
                    } else {
                        -manifold.data.normal
                    };
                    let mut depth = 0_f64;
                    let mut center = Vector::ZERO;
                    let mut weight = 0.;
                    // Multiple sample points describe one contact patch, not
                    // parallel springs with stiffness dependent on tessellation.
                    for pt in &manifold.points {
                        if pt.dist >= 0. {
                            continue;
                        }
                        depth = depth.max(-pt.dist);
                        center += (if first { pt.local_p1 } else { pt.local_p2 }) * -pt.dist;
                        weight -= pt.dist;
                    }
                    if weight == 0. {
                        continue;
                    }
                    self.indentations.push(Indentation {
                        normal: n,
                        point: a.position().transform_point(center / weight),
                        depth,
                    });
                }
                distinct_segments(&mut self.indentations, a_tread.radius);
                for &Indentation {
                    normal: n,
                    point,
                    depth,
                } in &self.indentations
                {
                    let opposite = point - n * depth;
                    let first = contact_tread(a_tread, a, n, point);
                    let second = b_tread.map(|t| contact_tread(t, b, -n, opposite));
                    let Some(load) = compress(first, second, depth) else {
                        continue;
                    };
                    let offset = |c: &Collider, normal: Vector, tread: Tread, depth: f64| {
                        let axis = c.rotation() * Vector::Y;
                        axis.cross(normal) * tread.pressure_offset(depth)
                    };
                    let mut center = offset(a, n, first.0, load.x);
                    if let Some((t, _)) = second {
                        center = (center + offset(b, -n, t, load.y)) * 0.5;
                    }
                    let point = point - n * load.x + center;
                    if load.x > 0. {
                        self.mounted[i].patches.push((n, load.x));
                    }
                    if let Some(j) = j
                        && load.y > 0.
                    {
                        self.mounted[j].patches.push((-n, load.y));
                    }
                    let friction = super::contact_materials::tire_friction(
                        a,
                        b,
                        self.mounted[i].wheel.foam_grip_scale.unwrap_or(1.),
                    );
                    if let Some(patch) = Patch::new(
                        &sim.bodies,
                        [a, b],
                        point,
                        n,
                        load,
                        dt,
                        (self.mounted[i].wheel, friction),
                    ) {
                        self.contacts.push(patch);
                    }
                }
            }
        }
    }
}

fn contact_tread(tread: Tread, collider: &Collider, normal: Vector, point: Vector) -> (Tread, f64) {
    let local = collider.position().inverse_transform_point(point);
    // HullCache maps the CAD cylinder Z axle onto Rapier Y. Use the
    // surface point because a side contact can have a purely axial normal.
    (
        tread.facing((-local.z).atan2(local.x)),
        contact_stroke(tread, collider, normal, point),
    )
}

fn contact_stroke(tread: Tread, collider: &Collider, normal: Vector, point: Vector) -> f64 {
    let axis = collider.rotation() * Vector::Y;
    let radius = axis.cross(point - collider.translation()).length();
    // The web can bend sideways at the rim but is fixed at the bore.
    // Bound this travel by the midplane, even at the outermost tip.
    let free = ((radius - (tread.radius - tread.stroke)) / tread.stroke).clamp(0., 1.);
    let axial = 0.5 * tread.width * free;
    (tread.stroke * axis.cross(normal).length()).hypot(axial * axis.dot(normal))
}

impl super::robot::RobotPhysics {
    pub(super) fn solve_flex(&mut self, sim: &mut PhysicsWorld, dt: f64) {
        self.flex.prepare(sim, dt);
        if self.flex.contacts.is_empty() {
            return;
        }
        self.mechanics.begin_flex(sim, dt);
        // A free roller recoils much more than the same roller on its axle.
        // Project each sweep before measuring slip on the next one.
        for pass in 0..sim.integration_parameters.num_solver_iterations {
            let patches = &mut self.flex.contacts;
            if pass % 2 == 0 {
                for patch in patches {
                    patch.solve(&mut sim.bodies);
                }
            } else {
                for patch in patches.iter_mut().rev() {
                    patch.solve(&mut sim.bodies);
                }
            }
            self.project(sim);
        }
        self.mechanics.end_flex();
    }
}

#[test]
fn compound_seams_share_one_tread_segment() {
    let sample = |angle: f64, depth| Indentation {
        normal: Vector::new(angle.cos(), 0., angle.sin()),
        point: Vector::ZERO,
        depth,
    };
    let mut samples = vec![
        sample(0.1, 0.001),
        sample(0., 0.003),
        sample(0., 0.003),
        sample(0.9, 0.001),
        sample(std::f64::consts::PI, 0.002),
    ];
    distinct_segments(&mut samples, 0.025);
    assert_eq!(samples.len(), 3);
    assert_eq!(samples[0].depth, 0.003);
    assert_eq!(samples[1].depth, 0.002);
    assert_eq!(samples[2].depth, 0.001);
}

#[test]
fn axial_compliance_is_confined_to_the_web() {
    let tread = crate::components::wheel::FlexWheel::detect("217-6350")
        .unwrap()
        .tread(0.0206375, 0.0127);
    let wheel = ColliderBuilder::cylinder(tread.width / 2., tread.radius)
        .translation(Vector::new(1., 2., 3.))
        .rotation(Vector::Z * 0.8)
        .build();
    let axis = wheel.rotation() * Vector::Y;
    let radial = wheel.rotation() * Vector::X;
    let center = wheel.translation() + axis * (tread.width / 2.);
    let rim = center + radial * tread.radius;
    assert!(contact_stroke(tread, &wheel, axis, center) < 1e-12);
    assert!((contact_stroke(tread, &wheel, axis, rim) - tread.width / 2.).abs() < 1e-12);
    assert!((contact_stroke(tread, &wheel, radial, rim) - tread.stroke).abs() < 1e-12);
}
