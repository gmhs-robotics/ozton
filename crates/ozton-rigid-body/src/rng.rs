//! Deterministic PRNG for reproducible sensor noise, Monte Carlo sweeps, and optimization.

#[derive(Clone, Copy, Debug)]
pub struct SimRng {
    state: u64,
}

impl SimRng {
    pub const DEFAULT_SEED: u64 = 0x2800_2A00_CAFE_BABE;

    pub fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 { Self::DEFAULT_SEED } else { seed },
        }
    }

    pub fn from_env() -> Self {
        let seed = std::env::var("OZTON_SIM_SEED")
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .unwrap_or(Self::DEFAULT_SEED);
        Self::new(seed)
    }

    /// SplitMix64 next u64 — fast, statistically strong, zero external deps.
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    pub fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    /// Uniform in `[lo, hi)`.
    pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_f64()
    }

    /// Standard normal sample `N(0, 1)` via Box-Muller transform.
    pub fn next_gaussian(&mut self) -> f64 {
        let u1 = self.next_f64().max(1e-12);
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (core::f64::consts::TAU * u2).cos()
    }

    /// Derive a deterministic child stream for parallel workers or subsystems.
    pub fn fork(&mut self, tag: u64) -> Self {
        Self::new(self.next_u64() ^ tag.wrapping_mul(0xD6E8_FEB8_6659_FD93))
    }
}

impl Default for SimRng {
    fn default() -> Self {
        Self::new(Self::DEFAULT_SEED)
    }
}
