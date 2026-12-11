//! Nonblocking motor health feedback for driver control. No actuation changes.
use std::time::{Duration, Instant};

use ozton_diagnostics::log_event;
use ozton_drivetrain::Drive;

#[cfg(feature = "vex")]
use vexide::prelude::{Controller, Motor};

use crate::{AssistContext, DriveAssist};

const SAMPLE_PERIOD: Duration = Duration::from_millis(100);
const OVERLOAD_TIME: Duration = Duration::from_millis(500);
const REMINDER: Duration = Duration::from_secs(8);
const HIGH_CURRENT: f64 = 2.2;

/// A snapshot of a motor's health. Temperature is in Celsius; current is in amperes.
#[derive(Clone, Copy, Debug, Default)]
pub struct MotorHealth {
    pub temperature: Option<f64>,
    pub current: Option<f64>,
    pub over_current: bool,
    pub over_temperature: bool,
}

impl MotorHealth {
    /// Sample a V5 smart motor without changing its output.
    #[cfg(feature = "vex")]
    pub fn read(motor: &Motor) -> Self {
        Self {
            temperature: motor.temperature().ok().filter(|v| v.is_finite()),
            current: motor.current().ok().filter(|v| v.is_finite()),
            over_current: motor.is_over_current() == Ok(true),
            over_temperature: motor.is_over_temperature() == Ok(true),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
enum Thermal {
    #[default]
    Normal,
    Warm,
    Half,
    Quarter,
    Eighth,
    Shutdown,
}

impl Thermal {
    fn from_temperature(c: f64) -> Self {
        if c >= 70.0 {
            Self::Shutdown
        } else if c >= 65.0 {
            Self::Eighth
        } else if c >= 60.0 {
            Self::Quarter
        } else if c >= 55.0 {
            Self::Half
        } else if c >= 50.0 {
            Self::Warm
        } else {
            Self::Normal
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
enum Alert {
    #[default]
    None,
    Current,
    Warm,
    Half,
    Quarter,
    Eighth,
    Shutdown,
}

impl Alert {
    fn pattern(self) -> &'static str {
        match self {
            Self::None => "",
            Self::Current => "..",
            Self::Warm => ".",
            Self::Half => "-",
            Self::Quarter => "--",
            Self::Eighth => "---",
            Self::Shutdown => "----",
        }
    }
}

/// Driver feedback for one monitored motor. Does not change drive commands.
pub struct MotorWarningAssist {
    name: &'static str,
    current_limit: f64,
    last_sample: Option<Instant>,
    overload_since: Option<Instant>,
    thermal: Thermal,
    alert: Alert,
    pending: bool,
    last_sent: Option<Instant>,
}

impl MotorWarningAssist {
    /// Start monitoring a named motor using the V5 thermal stages and a 2.2 A
    /// sustained current threshold (the firmware flag is always honored).
    pub const fn new(name: &'static str) -> Self {
        Self {
            name,
            current_limit: HIGH_CURRENT,
            last_sample: None,
            overload_since: None,
            thermal: Thermal::Normal,
            alert: Alert::None,
            pending: false,
            last_sent: None,
        }
    }

    /// Override the sustained current threshold for a different motor rating.
    /// Invalid or nonpositive values leave the existing threshold unchanged.
    #[must_use]
    pub fn with_current_limit(mut self, amperes: f64) -> Self {
        if amperes.is_finite() && amperes > 0.0 {
            self.current_limit = amperes;
        }
        self
    }

    fn observe(&mut self, now: Instant, health: MotorHealth) {
        if let Some(c) = health.temperature.filter(|value| value.is_finite()) {
            // Retain the higher stage until one full reported step below its
            // entry boundary. The VEX firmware has its own thermal hysteresis.
            let observed = Thermal::from_temperature(c);
            let cooling = Thermal::from_temperature(c + 4.0);
            if observed >= self.thermal || cooling < self.thermal {
                self.thermal = observed;
            }
        }
        let high = health
            .current
            .is_some_and(|a| a.is_finite() && a.abs() >= self.current_limit);
        if high {
            self.overload_since.get_or_insert(now);
        } else {
            self.overload_since = None;
        }
        let overloaded = health.over_current
            || self
                .overload_since
                .is_some_and(|start| now.saturating_duration_since(start) >= OVERLOAD_TIME);
        let thermal_alert = match self.thermal {
            Thermal::Normal => Alert::None,
            Thermal::Warm => Alert::Warm,
            Thermal::Half => Alert::Half,
            Thermal::Quarter => Alert::Quarter,
            Thermal::Eighth => Alert::Eighth,
            Thermal::Shutdown => Alert::Shutdown,
        };
        let next = thermal_alert
            .max(if health.over_temperature {
                Alert::Half
            } else {
                Alert::None
            })
            .max(if overloaded {
                Alert::Current
            } else {
                Alert::None
            });
        if next != self.alert {
            if next > self.alert {
                self.pending = true;
                log_event!(
                    Warn,
                    "motor_health",
                    "{} warning: {next:?}, temp={:?} C, current={:?} A",
                    self.name,
                    health.temperature,
                    health.current
                );
            }
            self.alert = next;
            if next == Alert::None {
                self.pending = false;
                self.last_sent = None;
            }
        }
    }

    /// Poll from an existing driver loop. Controller busy/disconnected errors
    /// are retried on a later tick; this never waits for rumble to complete.
    #[cfg(feature = "vex")]
    pub fn update(&mut self, controller: &mut Controller, read: impl FnOnce() -> MotorHealth) {
        self.update_with(read, |pattern| controller.try_rumble(pattern).is_ok());
    }

    /// Poll with a custom feedback sink. Return true if the alert was accepted.
    pub fn update_with(
        &mut self,
        read: impl FnOnce() -> MotorHealth,
        send: impl FnOnce(&'static str) -> bool,
    ) {
        self.tick(Instant::now(), read, send);
    }

    fn tick(
        &mut self,
        now: Instant,
        read: impl FnOnce() -> MotorHealth,
        send: impl FnOnce(&'static str) -> bool,
    ) {
        if self
            .last_sample
            .is_none_or(|last| now.saturating_duration_since(last) >= SAMPLE_PERIOD)
        {
            self.last_sample = Some(now);
            self.observe(now, read());
        }
        if self.alert != Alert::None
            && (self.pending
                || self
                    .last_sent
                    .is_none_or(|last| now.saturating_duration_since(last) >= REMINDER))
            && send(self.alert.pattern())
        {
            self.pending = false;
            self.last_sent = Some(now);
        }
    }

    /// Borrow a feedback sink and motor source for use inside a DriveAssists
    /// tuple. The warning state stays with this monitor between drive views.
    pub fn bind<'a, D: Drive + ?Sized + 'a, R, S>(
        &'a mut self,
        read: R,
        send: S,
    ) -> impl DriveAssist<D> + 'a
    where
        R: FnMut() -> MotorHealth + 'a,
        S: FnMut(&'static str) -> bool + 'a,
    {
        BoundWarning {
            warning: self,
            read,
            send,
        }
    }
}

struct BoundWarning<'a, R, S> {
    warning: &'a mut MotorWarningAssist,
    read: R,
    send: S,
}

impl<D, R, S> DriveAssist<D> for BoundWarning<'_, R, S>
where
    D: Drive + ?Sized,
    R: FnMut() -> MotorHealth,
    S: FnMut(&'static str) -> bool,
{
    fn apply(&mut self, _axes: &mut [f64; 2], _context: &AssistContext<'_, D>) {
        self.warning.update_with(&mut self.read, &mut self.send);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thermal_thresholds_match_v5_current_stages() {
        for (c, stage) in [
            (45.0, Thermal::Normal),
            (50.0, Thermal::Warm),
            (55.0, Thermal::Half),
            (60.0, Thermal::Quarter),
            (65.0, Thermal::Eighth),
            (70.0, Thermal::Shutdown),
        ] {
            assert_eq!(Thermal::from_temperature(c), stage);
        }
    }

    #[test]
    fn current_warning_requires_sustained_load_unless_firmware_flags_it() {
        let mut warning = MotorWarningAssist::new("test");
        let now = Instant::now();
        let health = || MotorHealth {
            temperature: Some(40.0),
            current: Some(2.3),
            over_current: false,
            over_temperature: false,
        };
        warning.observe(now, health());
        assert_eq!(warning.alert, Alert::None);
        warning.observe(now + OVERLOAD_TIME, health());
        assert_eq!(warning.alert, Alert::Current);
        let mut cool = health();
        cool.current = Some(0.2);
        warning.observe(now + OVERLOAD_TIME, cool);
        assert_eq!(warning.alert, Alert::None);
    }

    #[test]
    fn retries_busy_controller_and_rate_limits_samples_and_reminders() {
        use std::cell::Cell;

        let mut warning = MotorWarningAssist::new("test");
        let now = Instant::now();
        let reads = Cell::new(0);
        let sends = Cell::new(0);
        let read = || {
            reads.set(reads.get() + 1);
            MotorHealth {
                temperature: Some(55.0),
                ..MotorHealth::default()
            }
        };
        let send = |pattern| {
            assert_eq!(pattern, "-");
            sends.set(sends.get() + 1);
            sends.get() > 1
        };
        warning.tick(now, read, send);
        warning.tick(now + Duration::from_millis(10), read, send);
        warning.tick(now + Duration::from_millis(20), read, send);
        assert_eq!(reads.get(), 1);
        assert_eq!(sends.get(), 2);
        warning.tick(now + REMINDER + Duration::from_millis(10), read, send);
        assert_eq!(reads.get(), 2);
        assert_eq!(sends.get(), 3);
    }
}
