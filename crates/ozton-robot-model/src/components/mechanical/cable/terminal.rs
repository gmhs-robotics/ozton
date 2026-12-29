//! A fixed tie is exposed on the rim in the direction of the hole. A visible
//! tie takes a straight span. Behind the horizon the line leaves tangentially.
use rapier3d_f64::prelude::Vector;

use super::{
    Tie, Winding,
    geometry::{Arc, Site, tangent},
};
use crate::{CadConnector, ModelError};

impl<P: Copy> Site<P> {
    pub(super) fn attach(mut self, c: &CadConnector, tie: Option<Tie>) -> Result<Self, ModelError> {
        let offset = Vector::from(c.position_body_m) - self.center;
        if self.radius > 0. && offset.length() > ozton_rigid_body::CONTACT_TOLERANCE_M {
            self.tie = Some(Tie {
                radial: offset.normalize().into(),
                winding: tie.and_then(|t| t.winding),
            });
        } else if let Some(t) = tie {
            let v = Vector::from(t.radial);
            if self.radius <= 0. || !v.is_normalized() || v.dot(self.axis).abs() > 1e-6 {
                return Err(format!("Invalid rim attachment on {}", c.name).into());
            }
            self.tie = Some(t);
        }
        Ok(self)
    }

    /// Remember the first crossing on a centered end. It still slides freely
    /// unless the gesture would pull the line through the support.
    pub(super) fn depart(
        &mut self,
        local: Vector,
        fixed: Option<Tie>,
        departure: &mut Option<Vector>,
    ) -> bool {
        let d = local - self.center;
        let projected = d - self.axis * d.dot(self.axis);
        if projected.length() <= self.radius {
            return false;
        }
        let radial = *departure.get_or_insert_with(|| {
            fixed.map_or_else(|| projected.normalize(), |t| Vector::from(t.radial))
        });
        if radial.dot(d) < self.radius {
            let turn = self
                .tie
                .and_then(|t| t.winding)
                .unwrap_or_else(|| winding(self.axis, radial, d, true));
            self.tie = Some(Tie {
                radial: radial.into(),
                winding: Some(turn),
            });
        } else {
            self.tie = fixed;
        }
        true
    }

    pub(super) fn terminal_arc(self, contact: Vector, outgoing: bool) -> Option<Arc> {
        let anchor = self.center + Vector::from(self.tie?.radial) * self.radius;
        let mut arc = if outgoing {
            self.arc(anchor, contact)
        } else {
            self.arc(contact, anchor)
        };
        arc.terminal = true;
        Some(arc)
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
        if radial.dot(delta) >= self.radius {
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
    a: Site<P>,
    b: Site<P>,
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
        return Some((x, y, points));
    }
}
