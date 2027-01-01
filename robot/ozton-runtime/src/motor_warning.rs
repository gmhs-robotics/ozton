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
    pub over_current: bool,
    pub over_temperature: bool,
}

impl MotorHealth {
    pub fn from_motor(motor: &vexide::prelude::Motor) -> Self {
        Self {
            temperature_c: motor.temperature().ok().filter(|v| v.is_finite()),
            current_a: motor.current().ok().filter(|v| v.is_finite()),
            over_current: motor.is_over_current() == Ok(true),
            over_temperature: motor.is_over_temperature() == Ok(true),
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
    current_limit: f64,
    last_sample: Option<Instant>,
    high_current_since: Option<Instant>,
    current_clear_since: Option<Instant>,
    last_alert: Option<(Severity, Instant)>,
    warned_temp: Severity,
}

pub type MotorWarningAssist = MotorWarning;

impl MotorWarning {
    pub const fn new(name: &'static str) -> Self {
        Self {
            name,
            current_limit: HIGH_CURRENT_AMPS,
            last_sample: None,
            high_current_since: None,
            current_clear_since: None,
            last_alert: None,
            warned_temp: Severity::Nominal,
        }
    }

    /// Override the sustained current threshold (A) for a motor with a different rating.
    #[must_use]
    pub fn with_current_limit(mut self, amperes: f64) -> Self {
        if amperes.is_finite() && amperes > 0.0 {
            self.current_limit = amperes;
        }
        self
    }

    fn evaluate(&mut self, now: Instant, health: MotorHealth) -> Option<Severity> {
        if let Some(t) = health.temperature_c.filter(|t| t.is_finite()) {
            let observed = Severity::from_temp(t);
            let cooling = Severity::from_temp(t + 4.0);
            if observed >= self.warned_temp || cooling < self.warned_temp {
                self.warned_temp = observed;
            }
        }
        let temp_sev = if health.over_temperature {
            self.warned_temp.max(Severity::Hot55)
        } else {
            self.warned_temp
        };

        let current_sev = if health.over_current {
            self.high_current_since.get_or_insert(now);
            Severity::Current
        } else if health
            .current_a
            .is_some_and(|c| c.is_finite() && c.abs() >= self.current_limit)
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
        // The current-limit flag can cycle as the motor controller regulates
        // load. Rearm the rumble only after sustained measured recovery.
        if self.high_current_since.is_none() && health.current_a.is_some_and(f64::is_finite) {
            self.current_clear_since.get_or_insert(now);
        } else {
            self.current_clear_since = None;
        }
        if sev == Severity::Nominal {
            if matches!(self.last_alert, Some((Severity::Current, _)))
                && self
                    .current_clear_since
                    .is_none_or(|since| now.saturating_duration_since(since) < CURRENT_HOLD)
            {
                return None;
            }
            self.last_alert = None;
            return None;
        }
        let should_alert = match self.last_alert {
            None => true,
            Some((prev, at)) => sev > prev || now.saturating_duration_since(at) >= REMINDER_PERIOD,
        };
        if should_alert {
            self.last_alert = Some((sev, now));
            Some(sev)
        } else {
            None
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
        let current_edge = health.over_current && self.high_current_since.is_none();
        let alert = self.evaluate(now, health);
        if let Some(sev) = alert {
            let _ = controller.try_rumble(sev.rumble());
        }
        // Keep the hardware fault evidence even during rumble recovery.
        if let Some(sev) = alert.or(current_edge.then_some(Severity::Current)) {
            let _ = (self.name, sev);
            crate::log_event!(
                Warn,
                "motor_warning",
                "{} motor health warning ({sev:?}) current_a={:?} over_current={} temperature_c={:?} over_temperature={}",
                self.name,
                health.current_a,
                health.over_current,
                health.temperature_c,
                health.over_temperature
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn current_chatter_does_not_rearm_rumble_but_recovery_and_escalation_do() {
        let mut warning = MotorWarning::new("lift");
        let start = Instant::now();
        let overload = MotorHealth {
            over_current: true,
            ..MotorHealth::default()
        };
        let clear = MotorHealth {
            current_a: Some(0.5),
            ..MotorHealth::default()
        };
        assert_eq!(warning.evaluate(start, overload), Some(Severity::Current));
        for tick in 1..=6 {
            let sample = if tick % 2 == 0 { overload } else { clear };
            assert_eq!(warning.evaluate(start + SAMPLE_PERIOD * tick, sample), None);
        }
        assert_eq!(
            warning.evaluate(start + REMINDER_PERIOD, overload),
            Some(Severity::Current)
        );
        let recovery = start + REMINDER_PERIOD + SAMPLE_PERIOD;
        for tick in 0..=5 {
            assert_eq!(
                warning.evaluate(recovery + SAMPLE_PERIOD * tick, clear),
                None
            );
        }
        let next = recovery + CURRENT_HOLD + SAMPLE_PERIOD;
        assert_eq!(warning.evaluate(next, overload), Some(Severity::Current));
        let hot = MotorHealth {
            over_temperature: true,
            ..overload
        };
        assert_eq!(
            warning.evaluate(next + SAMPLE_PERIOD, hot),
            Some(Severity::Hot55)
        );
    }
}
