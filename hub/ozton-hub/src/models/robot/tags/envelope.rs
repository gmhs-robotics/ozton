//! Bounds for printed tags and continuously swept CAD geometry.
use std::f64::consts::TAU;

use glam::DVec3;
use ozton_analysis::project::RobotTag;

use super::{Bounds, Face, BORDER, PLANE};

#[derive(Clone, Copy, Debug)]
pub(super) struct Envelope {
    pub min: DVec3,
    pub max: DVec3,
}

impl Envelope {
    pub fn of(mut points: impl Iterator<Item = DVec3>) -> Option<Self> {
        let first = points.find(|p| p.is_finite())?;
        Some(points.filter(|p| p.is_finite()).fold(
            Self {
                min: first,
                max: first,
            },
            |bounds, p| Self {
                min: bounds.min.min(p),
                max: bounds.max.max(p),
            },
        ))
    }

    pub fn print(tag: &RobotTag) -> Self {
        let (right, top) = tag.axes();
        let center = DVec3::new(tag.right_m, tag.forward_m, tag.height_m);
        let half = (DVec3::from_array(right).abs() + DVec3::from_array(top).abs())
            * (tag.size_m * BORDER / 2.);
        Self {
            min: center - half,
            max: center + half,
        }
    }

    pub fn intersects(self, other: Self) -> bool {
        // Pad the normal coordinate of each paper-thin print, while allowing
        // edge contact between neighbors in the same plane.
        (0..3).all(|axis| {
            let planar = self.max[axis] - self.min[axis] <= f64::EPSILON
                && other.max[axis] - other.min[axis] <= f64::EPSILON;
            if planar {
                (self.min[axis] - other.min[axis]).abs() <= PLANE
            } else {
                self.min[axis] < other.max[axis] && self.max[axis] > other.min[axis]
            }
        })
    }

    pub fn project(self, face: Face) -> Self {
        let a = face.project(self.min);
        let b = face.project(self.max);
        Self {
            min: a.min(b),
            max: a.max(b),
        }
    }

    pub fn blocks(self, footprint: Bounds, depth: f64) -> bool {
        // Protect the print and the outward viewing corridor over its quiet zone.
        self.max.z >= depth - PLANE
            && Bounds::from_corners(self.min.truncate() - PLANE, self.max.truncate() + PLANE)
                .overlaps(footprint)
    }

    fn corners(self) -> impl Iterator<Item = DVec3> {
        (0..8).map(move |bits| {
            DVec3::from_array(std::array::from_fn(|axis| {
                if bits & (1 << axis) == 0 {
                    self.min[axis]
                } else {
                    self.max[axis]
                }
            }))
        })
    }
}

#[derive(Clone, Copy)]
pub(super) enum Travel {
    Slide {
        axis: DVec3,
        range: [f64; 2],
    },
    Pivot {
        center: DVec3,
        axis: DVec3,
        range: [f64; 2],
    },
}

impl Travel {
    pub(super) fn reversed(self) -> Self {
        match self {
            Self::Slide { axis, range } => Self::Slide { axis: -axis, range },
            Self::Pivot {
                center,
                axis,
                range,
            } => Self::Pivot {
                center,
                axis: -axis,
                range,
            },
        }
    }

    pub(super) fn sweep(self, bounds: Envelope) -> Envelope {
        match self {
            Self::Slide {
                axis,
                range: [lo, hi],
            } => {
                let (a, b) = (axis * lo, axis * hi);
                Envelope {
                    min: bounds.min + a.min(b),
                    max: bounds.max + a.max(b),
                }
            }
            Self::Pivot {
                center,
                axis,
                range: [lo, hi],
            } => {
                // Rodrigues' rotation formula makes each coordinate a sinusoid.
                // Endpoints plus the interior extrema bound the entire arc.
                let points = bounds.corners().flat_map(|p| {
                    let offset = p - center;
                    let base = center + axis * axis.dot(offset);
                    let a = p - base;
                    let b = axis.cross(offset);
                    let evaluate = |t: f64| base + a * t.cos() + b * t.sin();
                    let mut points = [evaluate(lo); 8];
                    points[1] = evaluate(hi);
                    for i in 0..3 {
                        let peak = b[i].atan2(a[i]);
                        for (j, angle) in
                            [peak, peak + std::f64::consts::PI].into_iter().enumerate()
                        {
                            let t = lo + (angle - lo).rem_euclid(TAU);
                            if t <= hi {
                                points[2 + i * 2 + j] = evaluate(t);
                            }
                        }
                    }
                    points
                });
                Envelope::of(points).expect("finite CAD bounds and joint")
            }
        }
    }
}
