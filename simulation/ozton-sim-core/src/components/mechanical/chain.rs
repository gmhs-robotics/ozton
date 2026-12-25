//! Positive drive through an uncrossed chain. Slack is measured at the driven shaft.
use serde::{Deserialize, Serialize};

use crate::ConnectionKind;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chain {
    pub slack_rad: f64,
}
impl Chain {
    pub(crate) fn connect(self, ratio: f64) -> ConnectionKind {
        ConnectionKind::Chain {
            ratio_b_per_a: ratio,
            slack_rad: self.slack_rad,
        }
    }
    pub(crate) fn half_gap(self) -> f64 {
        self.slack_rad * 0.5
    }
}
