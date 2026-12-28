//! Trace the observations and decisions from each localization update.

use std::time::Duration;

use ozton_diagnostics::{
    channel_enabled,
    serial::{Frame, Level},
};
use ozton_log::Value;
use ozton_math::{localization::observation::RangeObservation, uom::si::f64::Length};

use crate::localizer::{DistanceReset, Localizer, MAX_RANGES, MotionObservations, Update};

mod particles;
mod samples;

const TRACKING: bool = channel_enabled("TRACKING_INPUT");
const DETAILS: bool = channel_enabled("LOCALIZATION") || channel_enabled("LOCALIZATION_RANGE");
pub(super) const ENABLED: bool =
    channel_enabled(ozton_log::mcl::KIND) || channel_enabled("ROBOT_POSE") || DETAILS || TRACKING;

const DETAIL_INTERVAL: Duration = Duration::from_millis(50);
const WHEEL_INTERVAL: Duration = Duration::from_millis(20);

#[derive(Default)]
pub(super) struct Telemetry {
    sequence: u64,
    particles: particles::Sampler,
    last_detail: Option<Duration>,
    last_wheels: Option<Duration>,
    last_reset: Option<&'static str>,
}

impl Telemetry {
    pub(super) fn record(
        &mut self,
        update: &Update,
        localizer: &Localizer<'_>,
        wheels: &[Option<Length>],
        readings: &[Option<RangeObservation>; MAX_RANGES],
        occluded: u8,
        rates: MotionObservations,
    ) {
        if !ozton_diagnostics::serial::recording_enabled() {
            return;
        }

        self.sequence += 1;
        let frame = Frame {
            sequence: self.sequence,
            time: update.raw.time,
        };
        if const { channel_enabled(ozton_log::mcl::KIND) } {
            self.particles.record(frame, update, localizer);
        }
        if const { channel_enabled("ROBOT_POSE") } {
            samples::pose(frame, update, localizer);
        }
        if !DETAILS && !TRACKING {
            return;
        }
        #[cfg(all(feature = "logging", target_os = "vexos"))]
        let pressure =
            ozton_diagnostics::serial::sd_enabled() && ozton_diagnostics::sd::under_pressure();
        #[cfg(not(all(feature = "logging", target_os = "vexos")))]
        let pressure = false;
        if TRACKING {
            self.tracking(frame, update, wheels, occluded, rates, pressure);
        }
        if !DETAILS {
            return;
        }
        let reset = match update.reset {
            DistanceReset::Idle => "idle",
            DistanceReset::Waiting => "waiting",
            DistanceReset::Applied { .. } => "applied",
            DistanceReset::Rejected => "rejected",
        };
        if const { channel_enabled("LOCALIZATION") } {
            frame.record(Level::Trace, "LOCALIZATION", format_args!(
                "estimator={},corrections_enabled={},trust={:?},correction={:?},reset={reset},reset_axes={},range_sensors={},forward_mps={:.4},lateral_mps={:.4},yaw_radps={:.4}",
                localizer.estimator_name(), localizer.corrections_enabled(), localizer.pose_trust(),
                update.correction, update.distance_reset_axes, localizer.range_count(),
                update.forward_velocity, update.lateral_velocity, update.angular_velocity,
            ));
        }
        let detail_interval = if pressure {
            Duration::from_millis(200)
        } else {
            DETAIL_INTERVAL
        };
        let detailed = self.last_reset != Some(reset)
            || self.last_detail.is_none_or(|last| {
                frame.time < last || frame.time.saturating_sub(last) >= detail_interval
            });
        self.last_reset = Some(reset);
        if !detailed {
            return;
        }
        self.last_detail = Some(frame.time);
        if const { channel_enabled("LOCALIZATION") } {
            samples::details(frame, update, localizer);
        }
        if const { channel_enabled("LOCALIZATION_RANGE") } {
            samples::ranges(frame, update, localizer, readings);
        }
    }

    fn tracking(
        &mut self,
        frame: Frame,
        update: &Update,
        wheels: &[Option<Length>],
        occluded: u8,
        rates: MotionObservations,
        pressure: bool,
    ) {
        let [left, right] = update.raw.drive.map(meters);
        frame.typed(
            Level::Trace,
            "TRACKING_INPUT",
            [
                ("left_m", Value::measurement(left)),
                ("right_m", Value::measurement(right)),
                (
                    "imu_rad",
                    Value::measurement(update.raw.imu.map_or(f64::NAN, |angle| angle.value)),
                ),
                ("occluded_mask", Value::Unsigned(u64::from(occluded))),
                (
                    "raw_forward_mps",
                    Value::measurement(rates.forward_rate.unwrap_or(f64::NAN)),
                ),
                (
                    "raw_yaw_radps",
                    Value::measurement(rates.yaw_rate.unwrap_or(f64::NAN)),
                ),
                (
                    "accel_right_mps2",
                    Value::measurement(rates.acceleration.map_or(f64::NAN, |a| a.x)),
                ),
                (
                    "accel_forward_mps2",
                    Value::measurement(rates.acceleration.map_or(f64::NAN, |a| a.y)),
                ),
            ],
        );
        // Keep raw pod data independent of lower-priority range diagnostics.
        let wheel_interval = if pressure {
            DETAIL_INTERVAL
        } else {
            WHEEL_INTERVAL
        };
        if self.last_wheels.is_none_or(|last| {
            frame.time < last || frame.time.saturating_sub(last) >= wheel_interval
        }) {
            self.last_wheels = Some(frame.time);
            for (index, travel) in wheels.iter().copied().enumerate() {
                frame.typed(
                    Level::Trace,
                    "TRACKING_WHEEL",
                    [
                        ("index", Value::Unsigned(index as u64)),
                        ("travel_m", Value::measurement(meters(travel))),
                    ],
                );
            }
        }
    }
}

fn meters(value: Option<Length>) -> f64 {
    value.map_or(f64::NAN, |length| length.value)
}
