//! Portable scene pacing, environment maps and spatial reconstruction for wgpu.
mod environment;
mod upscale;
use std::time::{Duration, Instant};

pub use environment::Panorama;
use serde::{Deserialize, Serialize};
pub use upscale::{UpscaleTarget, Upscaler};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SyncMode {
    #[default]
    On,
    Adaptive,
    Off,
}

impl SyncMode {
    pub fn present_mode(self) -> wgpu::PresentMode {
        match self {
            Self::On => wgpu::PresentMode::Fifo,
            Self::Adaptive => wgpu::PresentMode::AutoVsync,
            Self::Off => wgpu::PresentMode::AutoNoVsync,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scaling {
    #[default]
    Native,
    Quality,
    Balanced,
    Performance,
}

impl Scaling {
    pub fn ratio(self) -> f32 {
        match self {
            Self::Native => 1.,
            Self::Quality => 1. / 1.5,
            Self::Balanced => 1. / 1.7,
            Self::Performance => 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShadowSize {
    Low,
    #[default]
    High,
    Ultra,
}

impl ShadowSize {
    pub fn pixels(self) -> u32 {
        match self {
            Self::Low => 1024,
            Self::High => 2048,
            Self::Ultra => 4096,
        }
    }
}

/// Track a phase across refreshes. Late frames skip missed slots instead of
/// accumulating latency or queuing catch-up work on the renderer.
#[derive(Default)]
pub struct FramePacer {
    next: Option<Instant>,
    limit: u16,
}

impl FramePacer {
    pub fn admit(&mut self, now: Instant, fps: u16) -> bool {
        if fps != self.limit {
            self.next = None;
            self.limit = fps;
        }
        if fps == 0 {
            return true;
        }
        let interval = Duration::from_secs_f64(1. / f64::from(fps));
        let due = self.next.unwrap_or(now);
        if now < due {
            return false;
        }
        self.next = Some(if now >= due + interval { now } else { due } + interval);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_integer_refresh_and_stalls() {
        let start = Instant::now();
        let mut pacer = FramePacer::default();
        let count = (0..144)
            .filter(|i| pacer.admit(start + Duration::from_secs_f64(f64::from(*i) / 144.), 60))
            .count();
        assert_eq!(count, 60);
        let resumed = start + Duration::from_secs(3);
        assert!(pacer.admit(resumed, 60));
        assert!(!pacer.admit(resumed, 60));
        assert!(pacer.admit(resumed, 30));
        assert!(pacer.admit(resumed, 0));
    }
}
