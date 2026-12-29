//! Common tangents between circular guides in their local cross sections.
use std::f64::consts::TAU;

use rapier3d_f64::prelude::{Pose, Vector};

use super::route::Route;

#[derive(Clone, Copy)]
pub(super) struct Site<P> {
    pub body: P,
    pub center: Vector,
    /// Oriented in the direction of positive travel around a guide.
    pub axis: Vector,
    pub radius: f64,
    pub tie: Option<super::Tie>,
}

#[derive(Clone, Copy)]
pub(super) enum End {
    Start,
    Finish,
}

pub(super) struct Arc {
    pub terminal: Option<End>,
    pub center: Vector,
    pub axis: Vector,
    pub radial: Vector,
    pub angle: f64,
}

impl<P: Copy> Site<P> {
    pub(super) fn world(mut self, pose: Pose) -> Self {
        self.center = pose.transform_point(self.center);
        self.axis = pose.rotation * self.axis;
        if let Some(tie) = &mut self.tie {
            tie.radial = (pose.rotation * Vector::from(tie.radial)).into();
        }
        self
    }

    pub(super) fn arc(self, entry: Vector, exit: Vector) -> Arc {
        let radial = entry - self.center;
        let end = exit - self.center;
        let angle = self.axis.dot(radial.cross(end)).atan2(radial.dot(end));
        Arc {
            terminal: None,
            center: self.center,
            axis: self.axis,
            radial,
            angle: if angle.abs() < 1e-12 {
                0.
            } else {
                angle.rem_euclid(TAU)
            },
        }
    }
}

// For nonparallel axes, alternate the two point-to-circle solves until the
// endpoints agree to sub-nanometre precision. On each guide the span must
// be perpendicular to the radius. A terminal anchor instead faces its neighbour.
fn skew<P: Copy>(a: Site<P>, b: Site<P>, start: bool, end: bool) -> Option<[Vector; 2]> {
    let contact = |site: Site<P>, other: Vector, terminal: bool, outgoing: bool| {
        let d = other - site.center;
        let v = d - site.axis * d.dot(site.axis);
        let distance = v.length();
        if distance <= site.radius {
            return None;
        }
        let u = v / distance;
        let radial = if terminal {
            u
        } else {
            let cos = site.radius / distance;
            let side = if outgoing {
                u.cross(site.axis)
            } else {
                site.axis.cross(u)
            };
            u * cos + side * (1. - cos * cos).sqrt()
        };
        Some(site.center + radial * site.radius)
    };
    let mut y = b.center;
    // Bound the work for near-intersecting or ill-conditioned circles.
    for _ in 0..32 {
        let x = contact(a, y, start, true)?;
        let next = contact(b, x, end, false)?;
        if next.distance(y) < 1e-10 {
            return Some([x, next]);
        }
        y = next;
    }
    None
}

// Endpoints slide to the closest point on the surface along the outgoing span.
// Parallel guides share a normal. Signed radii select external or crossed tangents.
pub(super) fn tangent<P: Copy>(
    a: Site<P>,
    b: Site<P>,
    start: bool,
    end: bool,
) -> Option<[Vector; 2]> {
    if a.radius > 0. && b.radius > 0. && a.axis.cross(b.axis).length_squared() > 1e-12 {
        return skew(a, b, start, end);
    }
    let delta = b.center - a.center;
    let ra = if start { 0. } else { a.radius };
    let rb = if end { 0. } else { b.radius };
    let (mut x, mut y) = (a.center, b.center);
    if ra > 0. || rb > 0. {
        let axis = if ra > 0. { a.axis } else { b.axis };
        let rb = if ra > 0. && rb > 0. {
            let dot = a.axis.dot(b.axis);

            rb * dot.signum()
        } else {
            rb
        };
        let plane = delta - axis * axis.dot(delta);
        let d = plane.length();
        if d <= (ra - rb).abs() {
            return None;
        }
        let u = plane / d;
        let cos = (ra - rb) / d;
        let normal = u * cos + u.cross(axis) * (1. - cos * cos).sqrt();
        x += normal * ra;
        y += normal * rb;
    }
    let direction = y - x;
    let anchor = |axis: Vector, radius: f64| {
        let v = direction - axis * axis.dot(direction);
        (v.length() > radius).then(|| v.normalize() * radius)
    };
    if start && a.radius > 0. {
        x += anchor(a.axis, a.radius)?;
    }
    if end && b.radius > 0. {
        y -= anchor(b.axis, b.radius)?;
    }
    ((y - x).dot(direction) > 0.).then_some([x, y])
}

impl<P: Copy> Route<P> {
    /// Resolve all contacts in the current pose. Arc length is analytic, independent
    /// of display tessellation. Terminal arcs use the same tangent and length calculation as guides.
    pub(super) fn visit(
        &self,
        pose: impl Fn(P) -> Pose,
        mut span: impl FnMut(P, Vector, P, Vector),
        mut arc: impl FnMut(Arc),
    ) -> Option<f64> {
        let world = |s: Site<P>| s.world(pose(s.body));
        let mut prev = world(self.start);
        let mut entry = None;
        let mut length = 0.;
        for guide in self
            .guides
            .iter()
            .filter(|g| !g.derailed)
            .map(Some)
            .chain([None])
        {
            let next = world(guide.map_or(self.end, |g| g.entry));
            let (a, b, [x, y]) =
                super::terminal::span(prev, next, entry.is_none(), guide.is_none())?;
            if let Some(turn) = a.terminal_arc(x, true) {
                length += turn.angle * a.radius;
                arc(turn);
            }
            if prev.radius > 0.
                && let Some(incoming) = entry
            {
                let turn = prev.arc(incoming, x);
                length += turn.angle * prev.radius;
                arc(turn);
            }
            span(prev.body, x, next.body, y);
            length += x.distance(y);
            if let Some(turn) = b.terminal_arc(y, false) {
                length += turn.angle * b.radius;
                arc(turn);
            }
            if let Some(g) = guide {
                length += g.wrap_m;
                prev = world(g.exit);
                entry = Some(y);
            }
        }
        length.is_finite().then_some(length)
    }
}
