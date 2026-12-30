use serde::{Deserialize, Serialize};

/// A common event observed in one source and on the synchronized timeline.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Anchor {
    pub elapsed_us: i64,
    pub session_us: i64,
    /// Estimated timestamp error for this event when known.
    #[serde(default)]
    pub uncertainty_us: Option<u64>,
}

/// An affine map from recording playback time to synchronized session time.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ClockMap {
    pub first: Anchor,
    #[serde(default)]
    pub second: Option<Anchor>,
}

impl ClockMap {
    pub const fn identity() -> Self {
        Self {
            first: Anchor {
                elapsed_us: 0,
                session_us: 0,
                uncertainty_us: Some(0),
            },
            second: None,
        }
    }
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
        let delta = if let Some(end) = self.second {
            self.validate().ok()?;
            // The product of two absolute i64 differences fits in u128.
            let numerator =
                diff.unsigned_abs() * u128::from(end.session_us.abs_diff(self.first.session_us));
            let denominator = u128::from(end.elapsed_us.abs_diff(self.first.elapsed_us));
            let magnitude =
                numerator / denominator + u128::from((numerator % denominator) * 2 >= denominator);
            i128::try_from(magnitude).ok()? * diff.signum()
        } else {
            diff
        };
        i128::from(self.first.session_us)
            .checked_add(delta)?
            .try_into()
            .ok()
    }

    /// Bound from the declared anchor errors. No extrapolation bound is assumed.
    pub fn uncertainty_us(self, elapsed_us: i64) -> Option<u64> {
        let Some(end) = self.second else {
            return self.first.uncertainty_us;
        };
        if elapsed_us == self.first.elapsed_us {
            return self.first.uncertainty_us;
        }
        if elapsed_us == end.elapsed_us {
            return end.uncertainty_us;
        }
        if !(self.first.elapsed_us..end.elapsed_us).contains(&elapsed_us) {
            return None;
        }
        Some(self.first.uncertainty_us?.max(end.uncertainty_us?))
    }

    pub fn elapsed_us(self, session_us: i64) -> f64 {
        let diff = i128::from(session_us) - i128::from(self.first.session_us);
        self.first.elapsed_us as f64 + diff as f64 * self.source_seconds_per_session_second()
    }
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
pub struct ClockSegment {
    /// First producer playback time covered by this new alignment, inclusive.
    pub start_elapsed_us: i64,
    pub clock: ClockMap,
}

#[test]
fn extreme_anchor_ranges_and_rounding_are_exact() {
    let mut clock = ClockMap::identity();
    clock.first.elapsed_us = i64::MIN;
    clock.first.session_us = i64::MIN;
    clock.second = Some(Anchor {
        elapsed_us: i64::MAX,
        session_us: i64::MAX,
        uncertainty_us: Some(5),
    });
    assert_eq!(clock.session_us(1), Some(1));
    assert_eq!(clock.session_us(i64::MAX), Some(i64::MAX));
    let mut clock = ClockMap::identity();
    clock.second = Some(Anchor {
        elapsed_us: 2,
        session_us: 1,
        uncertainty_us: None,
    });
    assert_eq!(clock.session_us(1), Some(1));
    assert_eq!(clock.session_us(-1), Some(-1));
    assert_eq!(clock.uncertainty_us(1), None);
}
