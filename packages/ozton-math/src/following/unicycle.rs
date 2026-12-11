//! Allocation-free unicycle control laws, independent of hardware and scheduling.

use crate::numeric::sqrt;

/// Nonlinear RAMSETE trajectory feedback (SI units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ramsete {
    b: f64,
    zeta: f64,
}

impl Default for Ramsete {
    fn default() -> Self {
        Self { b: 2.0, zeta: 0.7 }
    }
}

impl Ramsete {
    pub const fn new(b: f64, zeta: f64) -> Option<Self> {
        if b.is_finite() && b > 0.0 && zeta > 0.0 && zeta <= 1.0 {
            Some(Self { b, zeta })
        } else {
            None
        }
    }

    pub const fn parameters(self) -> (f64, f64) {
        (self.b, self.zeta)
    }

    /// Body-frame error: forward, left, counterclockwise heading.
    /// Reference and output: signed forward m/s, counterclockwise rad/s.
    pub fn calculate(self, error: [f64; 3], reference: [f64; 2]) -> [f64; 2] {
        let [x, y, theta] = error;
        let [v, w] = reference;
        let gain = 2.0 * self.zeta * sqrt(w * w + self.b * v * v);
        let sinc = if theta.abs() < 1e-6 {
            1.0 - theta * theta / 6.0
        } else {
            libm::sin(theta) / theta
        };
        [
            v * libm::cos(theta) + gain * x,
            w + gain * theta + self.b * v * sinc * y,
        ]
    }
}

/// Finite-horizon, discrete linear time-varying unicycle LQR.
/// The reference is linearized at each timed sample, including curvature.
/// Diagonal Q and R are positive cost weights, not feedback gains.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LtvLqr {
    state: [f64; 3],
    input: [f64; 2],
}

/// Precomputed feedback gains for a time-parameterized trajectory.
pub struct LqrSchedule {
    gains: alloc::vec::Vec<[glam::DVec3; 2]>,
    period: f64,
}

impl Default for LtvLqr {
    fn default() -> Self {
        Self {
            state: [4.0, 16.0, 4.0],
            input: [1.0, 1.0],
        }
    }
}

impl LtvLqr {
    pub const fn new(state: [f64; 3], input: [f64; 2]) -> Option<Self> {
        let mut i = 0;
        while i < state.len() {
            if !state[i].is_finite() || state[i] <= 0.0 {
                return None;
            }
            i += 1;
        }
        i = 0;
        while i < input.len() {
            if !input[i].is_finite() || input[i] <= 0.0 {
                return None;
            }
            i += 1;
        }
        Some(Self { state, input })
    }

    pub const fn weights(self) -> ([f64; 3], [f64; 2]) {
        (self.state, self.input)
    }

    /// Backward Riccati recursion with zero-order-hold discretization.
    /// Reference returns signed forward velocity and counterclockwise yaw rate.
    pub fn prepare(
        self,
        duration: f64,
        period: f64,
        reference: impl Fn(f64) -> [f64; 2],
    ) -> Option<LqrSchedule> {
        use glam::{DMat3, DVec3};
        if !duration.is_finite() || duration <= 0.0 || !period.is_finite() || period <= 0.0 {
            return None;
        }
        let count = libm::ceil(duration / period) as usize;
        if count == 0 {
            return None;
        }
        let mut gains = alloc::vec::Vec::new();
        gains.try_reserve_exact(count).ok()?;
        gains.resize(count, [DVec3::ZERO; 2]);
        let q = DMat3::from_diagonal(DVec3::from_array(self.state));
        let mut p = q;
        for i in (0..count).rev() {
            let t = i as f64 * period;
            let dt = period;
            let [v, w] = reference(t);
            let a = DMat3::from_cols(
                DVec3::new(0.0, -w, 0.0),
                DVec3::new(w, 0.0, 0.0),
                DVec3::new(0.0, v, 0.0),
            );
            // exp(A dt) and the integral of exp(A t), using the same
            // convergent series. A is frozen over one control interval.
            let mut term = DMat3::IDENTITY;
            let mut ad = term;
            let mut integral = term * dt;
            for n in 1..=12 {
                term = (term * a) * (dt / f64::from(n));
                ad += term;
                integral += term * (dt / f64::from(n + 1));
            }
            let b0 = integral.x_axis;
            let b1 = integral.z_axis;
            let pb0 = p * b0;
            let pb1 = p * b1;
            let s00 = self.input[0] * dt + b0.dot(pb0);
            let s01 = b0.dot(pb1);
            let s11 = self.input[1] * dt + b1.dot(pb1);
            let det = s00 * s11 - s01 * s01;
            if !det.is_finite() || det <= 0.0 {
                return None;
            }
            let g0 = ad.transpose() * pb0;
            let g1 = ad.transpose() * pb1;
            let k0 = (g0 * s11 - g1 * s01) / det;
            let k1 = (g1 * s00 - g0 * s01) / det;
            gains[i] = [k0, k1];
            let outer = |a: DVec3, b: DVec3| DMat3::from_cols(a * b.x, a * b.y, a * b.z);
            p = q * dt + ad.transpose() * p * ad - outer(g0, k0) - outer(g1, k1);
            p = (p + p.transpose()) * 0.5;
        }
        Some(LqrSchedule { gains, period })
    }
}

impl LqrSchedule {
    /// Feedforward plus optimal linear feedback in body coordinates.
    pub fn calculate(&self, time: f64, error: [f64; 3], reference: [f64; 2]) -> [f64; 2] {
        let i = ((time / self.period) as usize).min(self.gains.len() - 1);
        let e = glam::DVec3::from_array(error);
        let [kv, kw] = self.gains[i];
        [reference[0] + kv.dot(e), reference[1] + kw.dot(e)]
    }
}
