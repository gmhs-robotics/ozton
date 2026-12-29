//! Uniform hanging span in the plane of the chain. Sample by arc length so
//! link spacing stays uniform on inclined as well as horizontal drives.
use glam::Vec3;

pub(super) struct Span {
    delta: Vec3,
    curve: Option<Curve>,
}

struct Curve {
    right: Vec3,
    up: Vec3,
    length: f64,
    a: f64,
    start: f64,
    origin: f64,
}

impl Span {
    pub fn new(delta: Vec3, length: f32, gravity: Vec3) -> Self {
        Self {
            delta,
            curve: Curve::fit(delta, length, gravity),
        }
    }

    pub fn at(&self, fraction: f32) -> Vec3 {
        let Some(c) = &self.curve else {
            return self.delta * fraction;
        };
        let s = c.start + f64::from(fraction) * c.length;
        let x = c.a * (libm::asinh(s / c.a) - c.origin);
        let y = libm::hypot(s, c.a) - libm::hypot(c.start, c.a);
        c.right * x as f32 + c.up * y as f32
    }
}

impl Curve {
    fn fit(delta: Vec3, length: f32, gravity: Vec3) -> Option<Self> {
        if length <= delta.length() {
            return None;
        }
        // Near vertical, the rise can differ from the full length by less
        // than one f32 ULP. Keep the projection and inverse hyperbolics in f64.
        let up = (-gravity.as_dvec3()).try_normalize()?;
        let delta = delta.as_dvec3();
        let length = f64::from(length);
        let rise = delta.dot(up);
        let horizontal = delta - rise * up;
        let width = horizontal.length();
        if rise.abs() >= length || width < length * f64::from(f32::EPSILON.sqrt()) {
            return None;
        }
        // Solve sinh(u)/u = sqrt(L² - rise²)/width for u = width/(2a).
        let ratio = (length * length - rise * rise).sqrt() / width;
        let (mut low, mut high) = (0.0, 1.0_f64);
        while libm::sinh(high) < ratio * high {
            high *= 2.;
        }
        for _ in 0..f32::MANTISSA_DIGITS {
            let mid = (low + high) * 0.5;
            if libm::sinh(mid) < ratio * mid {
                low = mid
            } else {
                high = mid
            }
        }
        let a = width / (2. * high);
        let origin = libm::atanh(rise / length) - high;
        Some(Self {
            right: horizontal.normalize().as_vec3(),
            up: up.as_vec3(),
            length,
            a,
            start: a * libm::sinh(origin),
            origin,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inclined_span_conserves_length_and_follows_gravity() {
        let delta = Vec3::new(0.04, 0., 0.10);
        let span = Span::new(delta, 0.112, Vec3::NEG_Z);
        assert!(span.at(1.).distance(delta) < 1e-6);
        assert!(span.at(0.5).z < delta.z * 0.5);
        let length: f32 = (0..1024)
            .map(|i| {
                span.at(i as f32 / 1024.)
                    .distance(span.at((i + 1) as f32 / 1024.))
            })
            .sum();
        assert!((length - 0.112).abs() < 1e-6, "{length}");
        for gravity in [Vec3::ZERO, delta] {
            assert_eq!(Span::new(delta, 0.112, gravity).at(0.5), delta * 0.5);
        }
        assert_eq!(
            Span::new(delta, delta.length(), Vec3::NEG_Z).at(0.5),
            delta * 0.5
        );
    }
}
