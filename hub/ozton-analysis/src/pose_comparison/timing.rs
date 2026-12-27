use serde_json::{json, Value};

use super::{seconds, Stream};
use crate::synchronized::ClockMap;

/// Seconds from each recording's origin to corresponding observed events.
#[derive(Clone, Copy)]
pub enum Alignment {
    ElapsedOrigins { left_s: f64, right_s: f64 },
    TwoEvents { left_s: [f64; 2], right_s: [f64; 2] },
    SharedClock,
    Synchronized { left: ClockMap, right: ClockMap },
}

pub(super) struct Timing {
    pub origins: [i128; 2],
    pub report: Value,
    scale: f64,
    left_rate: f64,
}

impl Timing {
    pub(super) fn elapsed_s(&self, left_delta_us: i128) -> f64 {
        seconds(left_delta_us) / self.left_rate
    }

    pub(super) fn right_rate(&self) -> f64 {
        self.left_rate * self.scale
    }

    pub(super) fn right_gap_us(&self, session_gap_us: i128) -> i128 {
        (session_gap_us as f64 * self.right_rate()).floor() as i128
    }

    pub(super) fn new(
        left: &Stream<'_>,
        right: &Stream<'_>,
        alignment: Alignment,
    ) -> Result<Self, crate::AnalysisError> {
        let mut left_rate = 1.0;
        let (events, scale, report) = match alignment {
            Alignment::Synchronized { left, right } => {
                left.validate()?;
                right.validate()?;
                left_rate = left.source_seconds_per_session_second();
                let right_rate = right.source_seconds_per_session_second();
                (
                    [
                        elapsed_us(left.elapsed_us(0) * 1e-6)?,
                        elapsed_us(right.elapsed_us(0) * 1e-6)?,
                    ],
                    right_rate / left_rate,
                    json!({
                        "basis": "synchronized_session",
                        "left_clock": left,
                        "right_clock": right,
                        "right_seconds_per_left_second": right_rate / left_rate,
                    }),
                )
            }

            Alignment::SharedClock => {
                let (origins, report) = left.shared_clock(right)?;
                return Ok(Self {
                    origins,
                    report,
                    scale: 1.0,
                    left_rate,
                });
            }
            Alignment::ElapsedOrigins { left_s, right_s } => {
                let events = [elapsed_us(left_s)?, elapsed_us(right_s)?];
                (
                    events,
                    1.0,
                    json!({
                        "basis": "caller_selected_elapsed_origins",
                        "left_origin_s": seconds(events[0]),
                        "right_origin_s": seconds(events[1]),
                        "clock_synchronization_verified": false
                    }),
                )
            }
            Alignment::TwoEvents { left_s, right_s } => {
                let first = [elapsed_us(left_s[0])?, elapsed_us(right_s[0])?];
                let left_span = elapsed_us(left_s[1])? - first[0];
                let right_span = elapsed_us(right_s[1])? - first[1];
                if left_span <= 0 || right_span <= 0 {
                    return Err("The second event must follow the first in both recordings".into());
                }
                let scale = right_span as f64 / left_span as f64;
                (
                    first,
                    scale,
                    json!({
                        "basis": "caller_selected_elapsed_events",
                        "left_events_s": left_s,
                        "right_events_s": right_s,
                        "right_seconds_per_left_second": scale,
                        "clock_synchronization_verified": false
                    }),
                )
            }
        };
        Ok(Self {
            origins: [
                left.session_origin_us() + events[0],
                right.session_origin_us() + events[1],
            ],
            scale,
            left_rate,
            report,
        })
    }

    pub(super) fn right_time(&self, left_delta_us: i128) -> i128 {
        let delta = if self.scale == 1.0 {
            left_delta_us
        } else {
            (left_delta_us as f64 * self.scale).round() as i128
        };
        self.origins[1].saturating_add(delta)
    }
}

fn elapsed_us(seconds: f64) -> Result<i128, crate::AnalysisError> {
    let micros = (seconds * 1e6).round();
    if !micros.is_finite() || micros.abs() > u64::MAX as f64 {
        return Err(
            "Elapsed events must be finite seconds within the recording clock range".into(),
        );
    }
    Ok(micros as i128)
}
