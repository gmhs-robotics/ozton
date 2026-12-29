//! Update contact order as the free end or the supports move.
use rapier3d_f64::prelude::{Pose, Vector};

use super::{
    Winding,
    geometry::Site,
    route::{Guide, Route},
};

impl<P: Copy> Route<P> {
    /// Re-evaluate each newly divided span before continuing down the string.
    /// With disjoint supports each insertion consumes a previously clear spacer.
    pub(super) fn follow(&mut self, pose: impl Fn(P) -> Pose + Copy) -> Option<()> {
        if self.spacers.is_empty() && self.start.tie.is_none() && self.end.tie.is_none() {
            return Some(());
        }
        let mut angles = std::mem::take(&mut self.angles);
        let mut previous = None;
        // A support can leave and re-enter once per sampled movement.
        for _ in 0..=2 * self.spacers.len() {
            let mut hit = None;
            let mut span = 0;
            let mut release = None;
            let mut i = 0;
            angles.clear();
            let mut contacts = [None, None];
            let path = self.visit(
                pose,
                |_, a, _, b| {
                    if hit.is_none() {
                        hit = self
                            .spacers
                            .iter()
                            .enumerate()
                            .filter(|(index, _)| {
                                !self
                                    .guides
                                    .iter()
                                    .any(|g| g.contact.is_some_and(|(j, _)| j == *index))
                            })
                            .filter_map(|(index, s)| {
                                let site = s.world(pose(s.body));
                                intercept(a, b, site).map(|(t, turn)| (span, index, turn, t))
                            })
                            .min_by(|a, b| a.3.total_cmp(&b.3));
                    }
                    span += 1;
                },
                |arc| {
                    if let Some(end) = arc.terminal {
                        contacts[end as usize] = Some((arc.axis, arc.angle));
                        return;
                    }
                    // A vanishing turn crosses the atan2 branch cut in reverse.
                    if self.guides[i]
                        .angle
                        .is_some_and(|prev| arc.angle - prev > std::f64::consts::PI)
                    {
                        release = Some(i);
                    }
                    angles.push(arc.angle);
                    i += 1;
                },
            );
            if path.is_none() {
                break;
            }
            // A new contact can invalidate a later tangent. Save the previous
            // winding and guides only when a second pass will be needed.
            if previous.is_none() && (hit.is_some() || release.is_some()) {
                previous = Some((self.start, self.end, self.guides.clone()));
            }
            for (site, contact) in [&mut self.start, &mut self.end].into_iter().zip(contacts) {
                if let Some(tie) = &mut site.tie {
                    tie.wrap_rad = contact.map_or(0., |(_, angle)| angle);
                    tie.winding = contact.map(|(axis, _)| {
                        if axis.dot(pose(site.body).rotation * site.axis) < 0. {
                            Winding::Negative
                        } else {
                            Winding::Positive
                        }
                    });
                }
            }
            if let Some(i) = release {
                self.guides.remove(i);
                continue;
            }
            for (g, angle) in self.guides.iter_mut().zip(angles.iter().copied()) {
                g.angle = Some(angle);
            }
            let Some((at, index, turn, _)) = hit else {
                self.angles = angles;
                return Some(());
            };
            let mut s = self.spacers[index];
            if turn == Winding::Negative {
                s.axis = -s.axis;
            }
            self.guides.insert(
                at,
                Guide {
                    entry: s,
                    exit: s,
                    wrap_m: 0.,
                    release: None,
                    elapsed: 0.,
                    derailed: false,
                    contact: Some((index, turn)),
                    angle: None,
                },
            );
        }
        if let Some((start, end, guides)) = previous {
            self.start = start;
            self.end = end;
            self.guides = guides;
        }
        self.angles = angles;
        None
    }
}

/// First ray/circle intersection in the cross section. A tangency alone
/// carries no reaction. Ignore a cursor inside a potential end support.
fn intercept<P>(a: Vector, b: Vector, s: Site<P>) -> Option<(f64, Winding)> {
    let project = |v: Vector| v - s.axis * v.dot(s.axis);
    let d = project(b - a);
    let offset = project(s.center - a);
    let length = d.length();
    if length == 0. || (offset - d).length() <= s.radius || offset.length() <= s.radius {
        return None;
    }
    let along = offset.dot(d) / length;
    let side = s.axis.dot(d.cross(offset)) / length;
    if along <= 0. || along >= length || side.abs() >= s.radius * (1. - 1e-10) {
        return None;
    }
    let t = (along - (s.radius * s.radius - side * side).sqrt()) / length;
    Some((
        t,
        if side >= 0. {
            Winding::Positive
        } else {
            Winding::Negative
        },
    ))
}
