//! Non-blocking thermal and over-current motor health rumbles for driver control.
use std::time::{Duration, Instant};

use vexide::prelude::Controller;

const SAMPLE_PERIOD: Duration = Duration::from_millis(100);
const REMINDER_PERIOD: Duration = Duration::from_secs(8);
const CURRENT_HOLD: Duration = Duration::from_millis(500);
const HIGH_CURRENT_AMPS: f64 = 2.2;

#[derive(Clone, Copy, Debug, Default)]
pub struct MotorHealth {
    pub temperature_c: Option<f64>,
    pub current_a: Option<f64>,
}

impl MotorHealth {
    pub fn from_motor(motor: &vexide::prelude::Motor) -> Self {
        Self {
            temperature_c: motor.temperature().ok(),
            current_a: motor.current().ok(),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
enum Severity {
    Nominal,
    Current,
    Warm50,
    Hot55,
    Hot60,
    Hot65,
    Critical70,
}

impl Severity {
    fn from_temp(temp: f64) -> Self {
        if temp >= 70.0 {
            Self::Critical70
        } else if temp >= 65.0 {
            Self::Hot65
        } else if temp >= 60.0 {
            Self::Hot60
        } else if temp >= 55.0 {
            Self::Hot55
        } else if temp >= 50.0 {
            Self::Warm50
        } else {
            Self::Nominal
        }
    }

    const fn rumble(self) -> &'static str {
        match self {
            Self::Nominal => "",
            Self::Current => "..",
            Self::Warm50 => ".",
            Self::Hot55 => "-",
            Self::Hot60 => "--",
            Self::Hot65 => "---",
            Self::Critical70 => "----",
        }
    }
}

/// Emits non-blocking controller rumble patterns when a monitored motor overheats or stalls.
pub struct MotorWarning {
    name: &'static str,
    last_sample: Option<Instant>,
    high_current_since: Option<Instant>,
    last_alert: Option<(Severity, Instant)>,
    warned_temp: Severity,
}

pub type MotorWarningAssist = MotorWarning;

impl MotorWarning {
    pub const fn new(name: &'static str) -> Self {
        Self {
            name,
            last_sample: None,
            high_current_since: None,
            last_alert: None,
            warned_temp: Severity::Nominal,
        }
    }

    pub fn update(&mut self, controller: &mut Controller, read: impl FnOnce() -> MotorHealth) {
        let now = Instant::now();
        if self
            .last_sample
            .is_some_and(|last| now.saturating_duration_since(last) < SAMPLE_PERIOD)
        {
            return;
        }
        self.last_sample = Some(now);
        let health = read();
        let temp_sev =
            health
                .temperature_c
                .filter(|t| t.is_finite())
                .map_or(Severity::Nominal, |t| {
                    let s = Severity::from_temp(t);
                    if s < self.warned_temp && t <= 46.0 {
                        Severity::Nominal
                    } else {
                        s
                    }
                });
        if temp_sev > self.warned_temp || temp_sev == Severity::Nominal {
            self.warned_temp = temp_sev;
        }

        let current_sev = if health
            .current_a
            .is_some_and(|c| c.is_finite() && c.abs() >= HIGH_CURRENT_AMPS)
        {
            let since = *self.high_current_since.get_or_insert(now);
            if now.saturating_duration_since(since) >= CURRENT_HOLD {
                Severity::Current
            } else {
                Severity::Nominal
            }
        } else {
            self.high_current_since = None;
            Severity::Nominal
        };

        let sev = temp_sev.max(current_sev);
        if sev == Severity::Nominal {
            return;
        }
        let should_alert = match self.last_alert {
            None => true,
            Some((prev, at)) => sev > prev || now.saturating_duration_since(at) >= REMINDER_PERIOD,
        };
        if should_alert {
            self.last_alert = Some((sev, now));
            let pattern = sev.rumble();
            let _ = controller.try_rumble(pattern);
            let _ = self.name;
            crate::log_event!(
                Warn,
                "motor_warning",
                "{} motor health warning ({sev:?})",
                self.name
            );
        }
    }
}
