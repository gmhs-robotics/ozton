//! VEX distance sensors, readiness, and packet freshness.

use std::time::Duration;

use ozton_diagnostics::log_event;
#[cfg(feature = "logging")]
use ozton_diagnostics::log_row;
use ozton_math::{
    localization::{observation::RangeModel, range::RangeGate},
    qty,
    uom::si::f64::{Angle as UomAngle, Length},
};
use vexide::{prelude::DistanceSensor, smart::SmartDevice, time::LowResolutionTime};

use crate::{
    mount::Vec3,
    range::{RangeObservation, RangeRoles, RangeSensorConfig},
    sensor_catalog::v5_distance as hardware,
};

mod compat {
    //! Compatibility for a distance status rejected by vexide.

    use vex_sdk::{
        vexDeviceDistanceConfidenceGet, vexDeviceDistanceDistanceGet, vexDeviceGetByIndex,
    };
    use vexide::{
        prelude::DistanceSensor,
        smart::{SmartDevice, distance::DistanceObjectError},
    };

    pub(super) const ALTERNATE_READY_STATUS: u32 = 0x84;

    pub(super) fn read_object(sensor: &DistanceSensor) -> Result<Option<(u32, f64)>, ()> {
        match sensor.object() {
            Ok(reading) => Ok(reading.map(|object| (object.distance, object.confidence))),
            Err(DistanceObjectError::BadStatusCode {
                code: ALTERNATE_READY_STATUS,
            }) => {
                let index = u32::from(sensor.port_number() - 1);
                // SAFETY: The owned SmartPort supplies a valid zero-based SDK index.
                let handle = unsafe { vexDeviceGetByIndex(index) };
                if handle.is_null() {
                    return Err(());
                }
                // SAFETY: object() validated the device type before reporting the
                // status error. The handle refers to that same VEXos-managed port.
                let (distance, confidence) = unsafe {
                    (
                        vexDeviceDistanceDistanceGet(handle),
                        vexDeviceDistanceConfidenceGet(handle),
                    )
                };
                // As in vexide, 9999 means no object and confidence is scaled by 63.
                Ok((distance != 9999).then_some((distance, f64::from(confidence) / 63.0)))
            }
            Err(_) => Err(()),
        }
    }
}
use compat::read_object;

// Poll for packet edges faster than the sensor's roughly 33 ms update interval.
const RANGE_POLL_PERIOD: Duration = Duration::from_millis(hardware::POLL_PERIOD_MS);
const MAX_POLL_GAP: Duration = Duration::from_millis(hardware::MAX_POLL_GAP_MS);

/// An owned distance sensor and its surveyed right/forward/up mounting point.
pub struct DistanceTracker {
    sensor: DistanceSensor,
    clock: PacketClock,
    last_poll: Option<Duration>,
    #[cfg(feature = "logging")]
    packet_report: PacketReport,
    latency: Duration,
    cached: Option<RangeObservation>,
    config: RangeSensorConfig,
}

impl DistanceTracker {
    /// Mount the device at a surveyed XYZ position and beam heading.
    pub fn at_mount(sensor: DistanceSensor, (position, bearing): (Vec3<Length>, UomAngle)) -> Self {
        Self {
            sensor,
            clock: PacketClock::default(),
            last_poll: None,
            #[cfg(feature = "logging")]
            packet_report: PacketReport::default(),
            latency: Duration::ZERO,
            cached: None,
            config: RangeSensorConfig {
                model: Some(RangeModel {
                    min_range: qty!((hardware::MIN_M) m),
                    max_range: qty!((hardware::MAX_M) m),
                    accuracy_floor: qty!((hardware::ACCURACY_FLOOR_M) m),
                    accuracy_fraction: hardware::ACCURACY_FRACTION,
                    short_confidence_sentinel: Some((
                        qty!((hardware::SHORT_CONFIDENCE_MAX_M) m),
                        hardware::SHORT_CONFIDENCE,
                    )),
                }),
                gate: RangeGate {
                    min_range: qty!((hardware::LOCALIZATION_MIN_M) m),
                    max_range: qty!((hardware::MAX_M) m),
                    min_confidence: hardware::MIN_CONFIDENCE,
                    max_age: qty!((hardware::MAX_AGE_S) s),
                    min_incidence: hardware::MIN_INCIDENCE,
                    edge_margin: qty!((hardware::EDGE_MARGIN_M) m),
                },
                sigma: qty!((hardware::OBSERVATION_SIGMA_M) m),
                ..RangeSensorConfig::at_mount((position, bearing))
            },
        }
    }

    /// Construct from a `Mounted<DistanceSensor>` produced by `#[ozton::main]`.
    pub fn mounted(mounted: crate::Mounted<DistanceSensor>) -> Self {
        Self::at_mount(mounted.device, mounted.mount)
    }

    /// Smart Port of the underlying distance sensor.
    pub fn port_number(&self) -> u8 {
        self.sensor.port_number()
    }

    /// Correct a characterized sensor transport/acquisition delay.
    #[must_use]
    pub fn with_latency(mut self, latency: Duration) -> Self {
        self.latency = latency;
        self
    }

    /// Correct a measured systematic range offset (subtracted from readings).
    #[must_use]
    pub fn with_bias(mut self, bias: Length) -> Self {
        self.config.bias = bias;
        self
    }

    /// Set the calibrated minimum measurement standard deviation for this sensor.
    /// Published distance-dependent accuracy remains a lower bound.
    #[must_use]
    pub fn with_sigma(mut self, sigma: Length) -> Self {
        self.config.sigma = sigma;
        self
    }

    /// Limit accepted ranges to a caller-selected maximum approximate error.
    /// Invalid or impossible budgets return None rather than silently broadening the gate.
    #[must_use]
    pub fn with_maximum_range_error(mut self, error: Length) -> Option<Self> {
        self.config.limit_accuracy(error).then_some(self)
    }

    /// Choose which localization algorithms may use this sensor.
    #[must_use]
    pub fn with_roles(mut self, roles: RangeRoles) -> Self {
        self.config = self.config.with_roles(roles);
        self
    }

    /// Override the measurement acceptance gate for this sensor.
    #[must_use]
    pub fn with_gate(mut self, gate: ozton_math::localization::range::RangeGate) -> Self {
        self.config.gate = gate;
        self
    }
}

/// Device timestamps identify packets. On the Brain their epoch can drift
/// relative to odometry, so timestamp observed arrivals on the odometry clock.
#[derive(Default)]
struct PacketClock {
    last: Option<(LowResolutionTime, Option<Duration>)>,
}

impl PacketClock {
    fn observe(&mut self, packet: LowResolutionTime, now: Duration) -> Option<Duration> {
        let time = match self.last {
            None => None,
            Some((previous, time)) if previous == packet => time,
            Some(_) => Some(now),
        };
        self.last = Some((packet, time));
        time
    }
}

#[cfg(feature = "logging")]
#[derive(Default)]
struct PacketReport {
    last: Option<(Duration, [bool; 3])>,
}

#[cfg(feature = "logging")]
impl PacketReport {
    fn due(&mut self, time: Duration, state: [bool; 3]) -> bool {
        const HEARTBEAT: Duration = Duration::from_millis(100);
        if self.last.is_none_or(|(last, previous)| {
            state != previous || time.checked_sub(last).is_none_or(|age| age >= HEARTBEAT)
        }) {
            self.last = Some((time, state));
            true
        } else {
            false
        }
    }
}

impl super::RangeSource for DistanceTracker {
    fn range_config(&self) -> RangeSensorConfig {
        self.config
    }
}

impl crate::TrackingSource for DistanceTracker {
    fn range_mount(&self) -> Option<RangeSensorConfig> {
        Some(self.config)
    }

    // Range sources are optional pose observations. A disconnected or slowly
    // booting sensor must not delay Tracking::new. Runtime packet validation
    // establishes readiness and requires a fresh packet before emitting data.
    fn sample(&mut self, sink: &mut crate::MeasurementSink<'_>) {
        self.poll(
            sink.time,
            sink.range_occluded,
            sink.range_index.unwrap_or(sink.source),
        );
        if let Some(range) = self.latest(sink.range_occluded) {
            sink.push(crate::Measurement::Range(range));
        }
    }
}

impl DistanceTracker {
    fn latest(&self, occluded: bool) -> Option<RangeObservation> {
        let mut observation = self.cached?;
        observation.occluded |= occluded;
        Some(observation)
    }

    fn poll(&mut self, time: Duration, occluded: bool, _index: usize) {
        if self
            .last_poll
            .is_some_and(|last| time.saturating_sub(last) < RANGE_POLL_PERIOD)
        {
            return;
        }
        if self
            .last_poll
            .is_none_or(|last| time.saturating_sub(last) > MAX_POLL_GAP)
        {
            self.clock = PacketClock::default();
        }
        let first_poll = self.last_poll.is_none();
        let observation = self.capture(time, occluded);
        if first_poll {
            log_event!(
                Info,
                "distance",
                "Port {} initial packet probe: {}",
                self.sensor.port_number(),
                if observation.is_ok() {
                    "responsive"
                } else {
                    "not ready"
                }
            );
        }
        if observation.is_err() {
            self.clock = PacketClock::default();
        }
        #[cfg(feature = "logging")]
        if const { ozton_diagnostics::channel_enabled("DISTANCE_PACKET") }
            && ozton_diagnostics::serial::recording_enabled()
        {
            let state = [
                observation.is_ok(),
                matches!(observation, Ok(Some(_))),
                occluded,
            ];
            if self.packet_report.due(time, state) {
                log_row!(
                    Trace,
                    "DISTANCE_PACKET",
                    "index={_index},port={},read_ok={},object={},occluded={occluded}",
                    self.sensor.port_number(),
                    state[0],
                    state[1]
                );
            }
        }
        self.cached = observation.ok().flatten();
        self.last_poll = Some(time);
    }

    fn capture(&mut self, now: Duration, occluded: bool) -> Result<Option<RangeObservation>, ()> {
        let before = self.sensor.timestamp().map_err(|_| ())?;
        // The Brain refreshes its packet cache every 10 ms, but the range
        // sensor produces measurements at about 30 Hz. Inspect packet edges
        // without repeatedly decoding the same measurement.
        if self.clock.last.is_some_and(|(packet, _)| packet == before) {
            return Ok(self.cached);
        }
        let object = read_object(&self.sensor)?;
        let after = self.sensor.timestamp().map_err(|_| ())?;
        if before != after {
            return Ok(None);
        }
        // A new packet arrived somewhere between the previous poll and
        // this one. Use the midpoint, then remove characterized transport lag.
        let arrival = self
            .last_poll
            .map_or(now, |last| last + now.saturating_sub(last) / 2);
        let timestamp = self
            .clock
            .observe(after, arrival.saturating_sub(self.latency));
        Ok(timestamp
            .zip(object)
            .map(|(timestamp, (millimeters, confidence))| RangeObservation {
                timestamp,
                distance: ozton_math::qty!((f64::from(millimeters)) mm),
                confidence,
                occluded,
            }))
    }
}
