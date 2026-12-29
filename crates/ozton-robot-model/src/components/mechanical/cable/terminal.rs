//! A fixed tie is exposed on the rim in the direction of the hole. A visible
//! tie takes a straight span. Behind the horizon the line leaves tangentially.
use std::f64::consts::TAU;

use rapier3d_f64::prelude::Vector;

use super::{
    Tie, Winding,
    geometry::{Arc, End, Site, tangent},
};
use crate::ModelError;

impl<P: Copy> Site<P> {
    pub(super) fn attach(
        mut self,
        point: Vector,
        tie: Option<Tie>,
        name: &str,
    ) -> Result<Self, ModelError> {
        let offset = point - self.center;
        if let Some(t) = tie
            && (!t.wrap_rad.is_finite()
                || t.wrap_rad < 0.
                || (t.wrap_rad > 0. && t.winding.is_none()))
        {
            return Err(format!("Invalid wrap on {name}").into());
        }
        if self.radius > 0. && offset.length() > ozton_rigid_body::CONTACT_TOLERANCE_M {
            self.tie = Some(Tie {
                radial: offset.normalize().into(),
                wrap_rad: tie.map_or(0., |t| t.wrap_rad),
                winding: tie.and_then(|t| t.winding),
            });
        } else if let Some(t) = tie {
            let v = Vector::from(t.radial);
            if self.radius <= 0. || !v.is_normalized() || v.dot(self.axis).abs() > 1e-6 {
                return Err(format!("Invalid rim attachment on {name}").into());
            }
            self.tie = Some(t);
        }
        Ok(self)
    }

    /// Lock the first exit from a centered support to its material point.
    pub(super) fn depart(&mut self, local: Vector) -> bool {
        let d = local - self.center;
        let projected = d - self.axis * d.dot(self.axis);
        if projected.length() <= self.radius {
            return false;
        }
        self.tie.get_or_insert_with(|| Tie {
            radial: projected.normalize().into(),
            winding: None,
            wrap_rad: 0.,
        });
        true
    }

    pub(super) fn terminal_arc(self, contact: Vector, outgoing: bool) -> Option<Arc> {
        let anchor = self.center + Vector::from(self.tie?.radial) * self.radius;
        let mut arc = if outgoing {
            self.arc(anchor, contact)
        } else {
            self.arc(contact, anchor)
        };
        // The tangent only determines the angle modulo a turn. Continue on
        // the nearest branch as both the attachment and its neighbour move.
        let previous = self.tie?.wrap_rad;
        if previous > 0. {
            arc.angle += TAU * ((previous - arc.angle) / TAU).round();
        }
        arc.terminal = Some(if outgoing { End::Start } else { End::Finish });
        Some(arc)
    }

    fn release(&mut self) {
        if let Some(t) = &mut self.tie {
            t.wrap_rad = 0.;
            t.winding = None;
        }
    }

    fn point(mut self) -> Self {
        if let Some(t) = self.tie.take() {
            self.center += Vector::from(t.radial) * self.radius;
            self.radius = 0.;
        }
        self
    }

    fn wrap(&mut self, other: Vector, outgoing: bool) -> bool {
        let Some(t) = self.tie else { return false };
        let radial = Vector::from(t.radial);
        let delta = other - self.center;
        if t.wrap_rad == 0. && radial.dot(delta) >= self.radius {
            return false;
        }
        let turn = t
            .winding
            .unwrap_or_else(|| winding(self.axis, radial, delta, outgoing));
        if turn == Winding::Negative {
            self.axis = -self.axis;
        }
        true
    }
}

pub(super) fn winding(axis: Vector, radial: Vector, delta: Vector, outgoing: bool) -> Winding {
    if (axis.dot(radial.cross(delta)) >= 0.) == outgoing {
        Winding::Positive
    } else {
        Winding::Negative
    }
}

/// Solve the straight candidate first, then replace obstructed point contacts
/// with tangencies. Recheck the opposite tie when one contact moves.
pub(super) fn span<P: Copy>(
    mut a: Site<P>,
    mut b: Site<P>,
    start: bool,
    end: bool,
) -> Option<(Site<P>, Site<P>, [Vector; 2])> {
    let (mut x, mut y) = (a.point(), b.point());
    let (mut first, mut last) = (start, end);
    loop {
        let points = tangent(x, y, first, last)?;
        if first && x.radius == 0. {
            let mut s = a;
            if s.wrap(points[1], true) {
                x = s;
                first = false;
                continue;
            }
        }
        if last && y.radius == 0. {
            let mut s = b;
            if s.wrap(points[0], false) {
                y = s;
                last = false;
                continue;
            }
        }
        // Once the last turn runs out the tie can point directly at the
        // neighbour. A later crossing may wind onto the opposite side.
        if x.terminal_arc(points[0], true)
            .is_some_and(|arc| arc.angle < 0.)
        {
            a.release();
            x = a.point();
            first = true;
            continue;
        }
        if y.terminal_arc(points[1], false)
            .is_some_and(|arc| arc.angle < 0.)
        {
            b.release();
            y = b.point();
            last = true;
            continue;
        }
        return Some((x, y, points));
    }
}
