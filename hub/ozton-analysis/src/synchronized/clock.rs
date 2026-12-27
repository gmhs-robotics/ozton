use serde::{Deserialize, Serialize};

/// A common event observed in one source and on the synchronized timeline.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Anchor {
    pub elapsed_us: i64,
    pub session_us: i64,
    /// Estimated timestamp error for this event when known.
    #[serde(default)]
    pub uncertainty_us: Option<u64>,
}

/// An affine map from recording playback time to synchronized session time.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ClockMap {
    pub first: Anchor,
    #[serde(default)]
    pub second: Option<Anchor>,
}

impl ClockMap {
    pub fn validate(self) -> Result<(), crate::AnalysisError> {
        if self.second.is_some_and(|end| {
            end.elapsed_us <= self.first.elapsed_us || end.session_us <= self.first.session_us
        }) {
            return Err("The second event must follow the first in both clock domains".into());
        }
        Ok(())
    }

    pub(crate) fn source_seconds_per_session_second(self) -> f64 {
        self.second.map_or(1.0, |end| {
            (i128::from(end.elapsed_us) - i128::from(self.first.elapsed_us)) as f64
                / (i128::from(end.session_us) - i128::from(self.first.session_us)) as f64
        })
    }

    pub fn session_us(self, elapsed_us: i64) -> Option<i64> {
        let diff = i128::from(elapsed_us) - i128::from(self.first.elapsed_us);
        let session_delta = diff as f64 / self.source_seconds_per_session_second();
        let at = i128::from(self.first.session_us).checked_add(session_delta.round() as i128)?;
        at.try_into().ok()
    }

    pub fn elapsed_us(self, session_us: i64) -> f64 {
        let diff = i128::from(session_us) - i128::from(self.first.session_us);
        self.first.elapsed_us as f64 + diff as f64 * self.source_seconds_per_session_second()
    }
}
