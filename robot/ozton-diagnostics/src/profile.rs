//! Allocation-free execution timing. Histograms are approximate and inclusive.
use std::time::Duration;

#[derive(Clone, Copy, Debug)]
#[repr(usize)]
pub enum Stage {
    Tracking,
    Localization,
    LocalizationLog,
    MclPredict,
    MclObserve,
    MotionTick,
    ControlInterval,
    Planner,
    HardwareReport,
    SdFlush,
    LocalizationTick,
    LocalizationInterval,
}
#[cfg(feature = "log-profile")]
const STAGES: [Stage; 12] = [
    Stage::Tracking,
    Stage::Localization,
    Stage::LocalizationLog,
    Stage::MclPredict,
    Stage::MclObserve,
    Stage::MotionTick,
    Stage::ControlInterval,
    Stage::Planner,
    Stage::HardwareReport,
    Stage::SdFlush,
    Stage::LocalizationTick,
    Stage::LocalizationInterval,
];
#[cfg(feature = "log-profile")]
const BOUNDS: [u64; 12] = [
    10, 25, 50, 100, 250, 500, 1000, 2000, 5000, 10000, 20000, 50000,
];

#[cfg(feature = "log-profile")]
#[derive(Clone, Copy)]
struct Stats {
    count: u64,
    total: u64,
    max: u64,
    over_budget: u64,
    budget_min: u64,
    budget_max: u64,
    histogram: [u64; BOUNDS.len() + 1],
}

#[cfg(feature = "log-profile")]
impl Stats {
    const EMPTY: Self = Self {
        count: 0,
        total: 0,
        max: 0,
        over_budget: 0,
        budget_min: u64::MAX,
        budget_max: 0,
        histogram: [0; BOUNDS.len() + 1],
    };

    fn add(&mut self, micros: u64, budget: u64) {
        self.count = self.count.saturating_add(1);
        self.total = self.total.saturating_add(micros);
        self.max = self.max.max(micros);
        self.budget_min = self.budget_min.min(budget);
        self.budget_max = self.budget_max.max(budget);
        self.over_budget += u64::from(micros > budget);
        self.histogram[BOUNDS.partition_point(|bound| *bound < micros)] += 1;
    }

    fn p95_upper(&self) -> u64 {
        let target = self.count.saturating_mul(95).div_ceil(100);
        let mut count = 0;
        for (i, n) in self.histogram.iter().enumerate() {
            count += n;
            if count >= target {
                return BOUNDS.get(i).copied().unwrap_or(self.max).min(self.max);
            }
        }
        self.max
    }
}

#[cfg(feature = "log-profile")]
static STATS: std::sync::Mutex<[Stats; STAGES.len()]> =
    std::sync::Mutex::new([Stats::EMPTY; STAGES.len()]);

/// Measure synchronous work, never hold a span across an await unless wall time is intended.
#[must_use]
pub struct Span {
    #[cfg(feature = "log-profile")]
    started: std::time::Instant,
    #[cfg(feature = "log-profile")]
    stage: Stage,
    #[cfg(feature = "log-profile")]
    budget: Duration,
}

impl Span {
    #[inline]
    pub fn new(stage: Stage) -> Self {
        Self::with_budget(stage, Duration::from_millis(10))
    }

    /// Measure synchronous work against a caller-supplied deadline.
    #[inline]
    pub fn with_budget(stage: Stage, budget: Duration) -> Self {
        #[cfg(not(feature = "log-profile"))]
        let _ = (stage, budget);
        Self {
            #[cfg(feature = "log-profile")]
            started: std::time::Instant::now(),
            #[cfg(feature = "log-profile")]
            stage,
            #[cfg(feature = "log-profile")]
            budget,
        }
    }
}

#[cfg(feature = "log-profile")]
impl Drop for Span {
    #[inline]
    fn drop(&mut self) {
        record(self.stage, self.started.elapsed(), self.budget);
    }
}

/// Record observed period or work against its own deadline.
#[inline]
pub fn record(stage: Stage, elapsed: Duration, budget: Duration) {
    #[cfg(feature = "log-profile")]
    if let Ok(mut stats) = STATS.try_lock() {
        stats[stage as usize].add(
            elapsed.as_micros().min(u128::from(u64::MAX)) as u64,
            budget.as_micros().min(u128::from(u64::MAX)) as u64,
        );
    }
    #[cfg(not(feature = "log-profile"))]
    let _ = (stage, elapsed, budget);
}

/// Emit one summary per active stage, then start a new window.
pub fn flush_summary() {
    #[cfg(feature = "log-profile")]
    {
        let snapshot = {
            let Ok(mut stats) = STATS.try_lock() else {
                return;
            };
            core::mem::replace(&mut *stats, [Stats::EMPTY; STAGES.len()])
        };
        for (stage, stats) in STAGES.into_iter().zip(snapshot) {
            if stats.count == 0 {
                continue;
            }
            crate::log_row!(
                Trace,
                "PROFILE",
                "stage={stage:?},count={},total_us={},mean_us={:.2},max_us={},p95_upper_us={},over_budget={},budget_min_us={},budget_max_us={}",
                stats.count,
                stats.total,
                stats.total as f64 / stats.count as f64,
                stats.max,
                stats.p95_upper(),
                stats.over_budget,
                stats.budget_min,
                stats.budget_max
            );
        }
    }
}
