use rapier3d_f64::prelude::*;

use super::super::contact_materials::material;
use crate::{
    components::wheel::{Tread, Wheel},
    friction_between,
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

pub(super) fn apply(
    bodies: &mut RigidBodySet,
    [a, b]: [&Collider; 2],
    point: Vector,
    n: Vector,
    load: Load,
    dt: f64,
    wheel: Wheel,
) {
    let sides = [a.parent(), b.parent()];
    let relative = |bodies: &RigidBodySet| {
        let [va, vb] =
            sides.map(|h| h.map_or(Vector::ZERO, |h| bodies[h].velocity_at_point(point)));
        va - vb
    };
    let inverse = |bodies: &RigidBodySet, dir: Vector| {
        sides
            .iter()
            .flatten()
            .map(|&h| {
                let body = &bodies[h];
                let m = body.mass_properties();
                let r = (point - body.center_of_mass()).cross(dir);
                (dir * m.effective_inv_mass).dot(dir) + r.dot(m.effective_world_inv_inertia * r)
            })
            .sum::<f64>()
    };
    let push = |bodies: &mut RigidBodySet, impulse: Vector| {
        for (h, j) in sides.into_iter().zip([-impulse, impulse]) {
            if let Some(h) = h {
                bodies[h].apply_impulse_at_point(j, point, true);
            }
        }
    };
    let inv = inverse(bodies, n);
    if inv <= 0. {
        return;
    }
    // Use the midpoint velocity across the impulse. Evaluating damping
    // only after the impulse biases the resting load. Infer the damping
    // ratio of a spring impact from the pair's lower coefficient of restitution.
    let restitution = a.restitution().min(b.restitution()).clamp(f64::EPSILON, 1.);
    let log = -libm::log(restitution);
    let damping = 2. * log / libm::hypot(log, std::f64::consts::PI) * (load.stiffness / inv).sqrt();
    let slope = damping + dt * load.stiffness;
    let j =
        dt * (load.force + slope * relative(bodies).dot(n)).max(0.) / (1. + 0.5 * dt * slope * inv);
    if j <= 0. {
        return;
    }
    push(bodies, n * j);
    let v = relative(bodies);
    let tangent = v - n * v.dot(n);
    if let Some(t) = tangent.try_normalize() {
        let slip = tangent.length();
        let mu = wheel.traction(slip, friction_between(material(a), material(b)));
        push(bodies, t * (slip / inverse(bodies, t)).min(mu * j));
    }
}
