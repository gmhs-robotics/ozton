use rapier3d_f64::prelude::*;

use crate::{
    FrictionPair,
    components::wheel::{Tread, Wheel},
};

pub(super) struct Load {
    pub x: f64,
    pub y: f64,
    pub force: f64,
    stiffness: f64,
}

pub(super) fn compress(a: (Tread, f64), b: Option<(Tread, f64)>, depth: f64) -> Option<Load> {
    let (t, p) = a;
    let (u, q) = b.unwrap_or((t, 0.));
    // Indent along the contact normal. Only the radial component can
    // expose the hub. This leaves the flat ends rigid and avoids a
    // singular force at grazing incidence.
    let limit_a = t.stroke * p;
    let limit_b = u.stroke * q;
    let d = depth.min(limit_a + limit_b);
    if d <= f64::EPSILON {
        return None;
    }
    // The two webs act in series. Split displacement at equal force,
    // bounded by the remaining stroke of each wheel.
    let mut lo = (d - limit_b).max(0.);
    let mut hi = d.min(limit_a);
    while hi - lo > 1e-9 {
        let mid = (lo + hi) / 2.;
        if t.response(mid).0 > u.response(d - mid).0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let x = ((lo + hi) / 2.).min(d);
    let y = d - x;
    let (f, k) = t.response(x);
    let (g, l) = u.response(y);
    if f.max(g) <= 0. {
        return None;
    }
    let stiffness = if x >= limit_a && y < limit_b {
        l
    } else if y >= limit_b && x < limit_a {
        k
    } else if k * l > 0. {
        k * l / (k + l)
    } else {
        k + l
    };
    Some(Load {
        x,
        y,
        force: f.max(g),
        stiffness,
    })
}

struct Contact {
    sides: [Option<RigidBodyHandle>; 2],
    point: Vector,
}

pub(super) struct Patch {
    contact: Contact,
    normal: Vector,
    wheel: Wheel,
    friction: FrictionPair,
    target: f64,
    slope: f64,
    denominator: f64,
    normal_impulse: f64,
    tangent_impulse: Vector,
}

impl Patch {
    pub(super) fn new(
        bodies: &RigidBodySet,
        [a, b]: [&Collider; 2],
        point: Vector,
        normal: Vector,
        load: Load,
        dt: f64,
        (wheel, friction): (Wheel, FrictionPair),
    ) -> Option<Self> {
        let contact = Contact {
            sides: [a.parent(), b.parent()],
            point,
        };
        let inverse = contact.inverse(bodies, normal);
        if inverse <= 0. {
            return None;
        }
        let restitution = a.restitution().min(b.restitution()).clamp(f64::EPSILON, 1.);
        let log = -libm::log(restitution);
        let damping =
            2. * log / libm::hypot(log, std::f64::consts::PI) * (load.stiffness / inverse).sqrt();
        // All patches see the same pre-impulse state. The other half of the
        // midpoint damping term uses the current constrained velocity.
        let slope = 0.5 * dt * (damping + dt * load.stiffness);
        let target = dt * load.force + slope * contact.relative(bodies).dot(normal);
        Some(Self {
            contact,
            normal,
            wheel,
            friction,
            target,
            slope,
            denominator: 1. + slope * inverse,
            normal_impulse: 0.,
            tangent_impulse: Vector::ZERO,
        })
    }

    pub(super) fn solve(&mut self, bodies: &mut RigidBodySet) {
        let n = self.normal;
        let residual =
            self.target + self.slope * self.contact.relative(bodies).dot(n) - self.normal_impulse;
        let next = (self.normal_impulse + residual / self.denominator).max(0.);
        self.contact.push(bodies, n * (next - self.normal_impulse));
        self.normal_impulse = next;
        let v = self.contact.relative(bodies);
        let tangent = v - n * v.dot(n);
        let mut impulse = self.tangent_impulse;
        if let Some(t) = tangent.try_normalize() {
            let inverse = self.contact.inverse(bodies, t);
            if inverse > 0. {
                impulse += tangent / inverse;
            }
        }
        let limit = self.wheel.traction(tangent.length(), self.friction) * next;
        impulse = impulse.clamp_length_max(limit);
        self.contact.push(bodies, impulse - self.tangent_impulse);
        self.tangent_impulse = impulse;
    }
}

impl Contact {
    fn relative(&self, bodies: &RigidBodySet) -> Vector {
        let [va, vb] = self
            .sides
            .map(|h| h.map_or(Vector::ZERO, |h| bodies[h].velocity_at_point(self.point)));
        va - vb
    }
    fn inverse(&self, bodies: &RigidBodySet, dir: Vector) -> f64 {
        self.sides
            .iter()
            .flatten()
            .map(|&h| ozton_rigid_body::point_inverse_mass(&bodies[h], self.point, dir))
            .sum()
    }
    fn push(&self, bodies: &mut RigidBodySet, impulse: Vector) {
        if impulse == Vector::ZERO {
            return;
        }
        for (h, j) in self.sides.into_iter().zip([-impulse, impulse]) {
            if let Some(h) = h {
                bodies[h].apply_impulse_at_point(j, self.point, true);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_sweeps_share_one_normal_and_friction_budget() {
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let body = bodies.insert(
            RigidBodyBuilder::dynamic()
                .additional_mass(1.)
                .linvel(Vector::X),
        );
        let moving = colliders.insert_with_parent(
            ColliderBuilder::ball(0.02).density(0.),
            body,
            &mut bodies,
        );
        bodies[body].recompute_mass_properties_from_colliders(&colliders);
        let fixed = ColliderBuilder::ball(0.02).build();
        let mut patch = Patch::new(
            &bodies,
            [&colliders[moving], &fixed],
            Vector::ZERO,
            Vector::Z,
            Load {
                x: 0.001,
                y: 0.,
                force: 10.,
                stiffness: 1000.,
            },
            0.002,
            (
                Wheel::default(),
                FrictionPair {
                    peak: 0.5,
                    sliding: 0.5,
                },
            ),
        )
        .unwrap();
        patch.solve(&mut bodies);
        let initial = bodies[body].linvel();
        assert!(initial.z < 0.);
        assert!((1. - initial.x + 0.5 * initial.z).abs() < 1e-10);
        for _ in 0..7 {
            patch.solve(&mut bodies);
        }
        assert!(bodies[body].linvel().distance(initial) < 1e-10);
        // An opposing constraint can unload the patch midway through a solve.
        bodies[body].apply_impulse(-Vector::Z * 10., true);
        patch.solve(&mut bodies);
        assert_eq!(patch.normal_impulse, 0.);
        assert_eq!(patch.tangent_impulse, Vector::ZERO);
        assert!((bodies[body].linvel().x - 1.).abs() < 1e-10);
    }
}
