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
        if sev == Severity::Nominal {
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
        if let Some(sev) = self.evaluate(now, health) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thermal_hysteresis_holds_each_stage_for_four_degrees() {
        let mut warning = MotorWarning::new("lift");
        let t0 = Instant::now();
        assert_eq!(
            warning.evaluate(
                t0,
                MotorHealth {
                    temperature_c: Some(60.0),
                    ..Default::default()
                }
            ),
            Some(Severity::Hot60)
        );
        // Cooling slightly below 60 C stays latched at Hot60 (no stage drop / re-trigger chatter).
        let t1 = t0 + Duration::from_secs(9);
        assert_eq!(
            warning.evaluate(
                t1,
                MotorHealth {
                    temperature_c: Some(58.0),
                    ..Default::default()
                }
            ),
            Some(Severity::Hot60)
        );
        // Dropping >= 4 C below 60 C (55.5 C) releases down to Hot55.
        let t2 = t1 + Duration::from_secs(9);
        assert_eq!(
            warning.evaluate(
                t2,
                MotorHealth {
                    temperature_c: Some(55.5),
                    ..Default::default()
                }
            ),
            Some(Severity::Hot55)
        );
    }

    #[test]
    fn firmware_flags_and_custom_current_limit_trigger_alerts() {
        let mut warning = MotorWarning::new("pivot").with_current_limit(1.1);
        let t0 = Instant::now();
        assert_eq!(
            warning.evaluate(
                t0,
                MotorHealth {
                    over_current: true,
                    ..Default::default()
                }
            ),
            Some(Severity::Current)
        );
        assert_eq!(
            warning.evaluate(
                t0 + Duration::from_millis(100),
                MotorHealth {
                    over_temperature: true,
                    ..Default::default()
                }
            ),
            Some(Severity::Hot55)
        );
    }
}
