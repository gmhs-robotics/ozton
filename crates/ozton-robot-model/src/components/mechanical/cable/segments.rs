//! Finite-diameter display geometry for the resolved contacts.
use std::{cell::RefCell, f64::consts::TAU};

use rapier3d_f64::prelude::{Pose, Rotation, Vector};

use super::{
    geometry::{Arc, End},
    route::Route,
};

enum Piece {
    Span(Vector, Vector),
    Wrap { arc: Arc, steps: usize },
}

impl Route<usize> {
    pub(super) fn segments(
        &self,
        pose: impl Fn(usize) -> Pose,
        mut segment: impl FnMut([f64; 3], [f64; 3]),
    ) -> Option<f64> {
        let pieces = RefCell::new(Vec::new());
        let length = self.visit(
            pose,
            |_, a, _, b| pieces.borrow_mut().push(Piece::Span(a, b)),
            |arc| {
                // Limit chord sagitta relative to the rope diameter so
                // thin strings remain on the outside of wide supports.
                let radius = arc.radial.length();
                let step = (4. * (self.diameter / (16. * radius)).min(1.).sqrt().asin())
                    .min(10_f64.to_radians());
                let steps = (arc.angle / step).ceil() as usize;
                pieces.borrow_mut().push(Piece::Wrap { arc, steps });
            },
        )?;
        let mut pieces = pieces.into_inner();
        // Authored turns are serialized as floats. Reject geometry beyond the
        // tessellation budget before emitting a partial string or allocating a mesh.
        const MAX_SEGMENTS_PER_STRING: usize = u16::MAX as usize;
        pieces
            .iter()
            .try_fold(MAX_SEGMENTS_PER_STRING, |remaining, piece| {
                remaining.checked_sub(match piece {
                    Piece::Span(..) => 1,
                    Piece::Wrap { steps, .. } => *steps,
                })
            })?;
        // Leave one rope diameter of clearance between consecutive turns at
        // equal angles. The free span meets the helix at its shifted tangent.
        let advance = |arc: &Arc| arc.axis * (2. * self.diameter * (arc.angle / TAU));
        for i in 0..pieces.len() {
            match &pieces[i] {
                Piece::Wrap { arc, .. } => match arc.terminal {
                    Some(End::Start) => {
                        let offset = advance(arc);
                        if let Some(Piece::Span(a, _)) = pieces.get_mut(i + 1) {
                            *a += offset;
                        }
                    }
                    Some(End::Finish) => {
                        let offset = advance(arc);
                        if let Some(Piece::Span(_, b)) =
                            i.checked_sub(1).and_then(|j| pieces.get_mut(j))
                        {
                            *b += offset;
                        }
                    }
                    None => {}
                },
                Piece::Span(..) => {}
            }
        }
        for piece in pieces {
            match piece {
                Piece::Span(a, b) => segment(a.into(), b.into()),
                Piece::Wrap { arc, steps } => {
                    let travel = match arc.terminal {
                        Some(End::Start) => advance(&arc),
                        Some(End::Finish) => -advance(&arc),
                        None => Vector::ZERO,
                    };
                    let start = match arc.terminal {
                        Some(End::Finish) => arc.center - travel,
                        _ => arc.center,
                    };
                    let mut prev = start + arc.radial;
                    for i in 1..=steps {
                        let t = i as f64 / steps as f64;
                        let next = start
                            + travel * t
                            + Rotation::from_axis_angle(arc.axis, arc.angle * t) * arc.radial;
                        segment(prev.into(), next.into());
                        prev = next;
                    }
                }
            }
        }
        Some(length)
    }
}
