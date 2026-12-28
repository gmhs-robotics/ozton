//! A closed, two-sprocket drive in the chain occurrence's local coordinates.
use std::f32::consts::{PI, TAU};

use glam::{Mat4, Vec3};

use super::{ROLLER_RADIUS, Route, catenary::Span};

#[derive(Clone, Debug, PartialEq)]
pub struct Drive {
    first: Vec3,
    delta: Vec3,
    along: Vec3,
    axis: Vec3,
    radius: f32,
    pitch: f32,
    teeth: f32,
    count: usize,
    phase: f32,
}

impl Route {
    /// Require a coplanar wheel with a half wrap of rollers at its pitch
    /// circle. Allow half a roller radius for the faceted CAD wrap.
    pub fn wraps(&self, center: Vec3, axle: Vec3, teeth: usize) -> bool {
        let tolerance = ROLLER_RADIUS / 2.;
        if teeth < 4
            || teeth >= self.pins.len()
            || (center - self.pins[0]).dot(self.axis).abs() > tolerance
        {
            return false;
        }
        let radius = self.pitch() / (2. * libm::sinf(PI / teeth as f32));
        axle.normalize_or_zero().cross(self.axis).length() * radius <= tolerance
            && axle.length_squared() > 0.
            && self
                .pins
                .iter()
                .filter(|p| (p.distance(center) - radius).abs() <= tolerance)
                .count()
                >= teeth / 2 - 1
    }

    /// Equal wheels split one full turn of links between their two wraps.
    /// Reject routes with room for another link per span (e.g. an idler).
    pub fn drive(&self, [a, b]: [Vec3; 2], teeth: usize) -> Option<Drive> {
        let count = self.pins.len();
        if teeth < 4 || teeth >= count {
            return None;
        }
        let project = |p: Vec3| p - self.axis * (p - self.pins[0]).dot(self.axis);
        let first = project(a);
        let delta = project(b) - first;
        let along = delta.try_normalize()?;
        let pitch = self.pitch();
        let radius = pitch / (2. * libm::sinf(PI / teeth as f32));
        let length = (count - teeth) as f32 * pitch * 0.5;
        if delta.length() <= 2. * radius || (length - delta.length()).abs() >= pitch {
            return None;
        }
        let tangent = first + along.cross(self.axis) * radius;
        let pin = self.pins.iter().min_by(|a, b| {
            a.distance_squared(tangent)
                .total_cmp(&b.distance_squared(tangent))
        })?;
        let phase = (*pin - tangent).dot(along) / pitch;
        Some(Drive {
            first,
            delta,
            along,
            axis: self.axis,
            radius,
            pitch,
            teeth: teeth as f32,
            count,
            phase,
        })
    }
}

impl Drive {
    /// Extract signed shaft rotation relative to the chain carrier. A full
    /// revolution advances an integer number of identical links, so seeking
    /// through body snapshots needs no accumulated rotation or time state.
    pub fn rotation(&self, from_rest: Mat4) -> f32 {
        let dir = from_rest.transform_vector3(self.along);
        self.axis
            .dot(self.along.cross(dir))
            .atan2(self.along.dot(dir))
    }

    pub fn travel_per_rad(&self) -> f32 {
        self.pitch * self.teeth / TAU
    }
    pub fn pitch(&self) -> f32 {
        self.pitch
    }
    pub fn slack(&self) -> f32 {
        (((self.count as f32 - self.teeth) * 0.5) * self.pitch - self.delta.length()).max(0.)
    }

    pub fn transforms(&self, radians: f32, gravity: Vec3) -> impl Iterator<Item = Mat4> + '_ {
        self.loaded_transforms(radians, 0., gravity)
    }

    pub fn loaded_transforms(
        &self,
        radians: f32,
        lead: f32,
        gravity: Vec3,
    ) -> impl Iterator<Item = Mat4> + '_ {
        let normal = self.along.cross(self.axis);
        let half = self.count as f32 * 0.5;
        let straight = half - self.teeth * 0.5;
        // The leading shaft feeds the outgoing span and takes up the return.
        let slack = self.slack();
        let lead = libm::atan2f(libm::sinf(lead), libm::cosf(lead));
        let shift = (lead * self.travel_per_rad()).clamp(-slack, slack);
        let down = gravity - self.axis * gravity.dot(self.axis);
        let spans =
            [shift, -shift].map(|s| Span::new(self.delta, self.delta.length() + slack + s, down));
        let phase = self.phase + radians * self.teeth / TAU;
        let pin = move |i: usize| {
            let s = (i as f32 + phase).rem_euclid(self.count as f32);
            let returning = s >= half;
            let t = if returning { s - half } else { s };
            let offset = if t < straight {
                let fraction = t / straight;
                let rise = spans[usize::from(returning)].at(if returning {
                    1. - fraction
                } else {
                    fraction
                });
                let side = if returning { -normal } else { normal };
                rise + self.radius * side
            } else {
                let (sin, cos) = libm::sincosf((t - straight) * TAU / self.teeth);
                let radial = self.radius * (cos * normal + sin * self.along);
                if returning {
                    -radial
                } else {
                    self.delta + radial
                }
            };
            self.first + offset
        };
        let mut start = pin(0);
        (1..=self.count).map(move |i| {
            let end = pin(i % self.count);
            let edge = end - start;
            let up = self.axis.cross(edge).normalize();
            let transform = Mat4::from_cols(
                (edge / self.pitch).extend(0.),
                up.extend(0.),
                self.axis.extend(0.),
                start.extend(1.),
            );
            start = end;
            transform
        })
    }
}
