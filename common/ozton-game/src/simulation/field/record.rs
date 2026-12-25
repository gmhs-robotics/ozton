//! Stable recording envelope. Unknown games still have readable totals and reports.
use judging::Report;

use super::*;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
pub enum ScoreVersion {
    #[default]
    #[serde(rename = "1")]
    V1,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct ScoreRecord {
    pub version: ScoreVersion,
    pub game_id: String,
    #[serde(default)]
    pub referee: Report,
    pub field_id: String,
    pub mode: MatchMode,
    pub red_score: i32,
    pub blue_score: i32,
    pub skills_score: i32,
    pub red_auton_bonus: i32,
    pub blue_auton_bonus: i32,
    pub red_awp: bool,
    pub blue_awp: bool,
    pub state: serde_json::Value,
}
impl ScoreRecord {
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        let json: serde_json::Value = serde_json::from_slice(bytes).ok()?;
        if ["version", "game_id", "state"]
            .iter()
            .any(|key| json.get(key).is_some())
        {
            serde_json::from_value(json).ok()
        } else {
            // Only the original format predates game IDs.
            serde_json::from_value::<ScoreBreakdown>(json)
                .ok()
                .map(Into::into)
        }
    }
    pub fn points_for_route(&self, route: &str) -> i32 {
        let route = route.to_ascii_lowercase();
        if matches!(self.mode, MatchMode::DriverSkills | MatchMode::CodingSkills) {
            self.skills_score
        } else if route.contains("red") {
            self.red_score
        } else if route.contains("blue") {
            self.blue_score
        } else {
            self.red_score.max(self.blue_score).max(self.skills_score)
        }
    }
    pub fn referee_score_detail(&self) -> Option<&str> {
        self.referee.score_detail.as_deref()
    }
}

#[test]
fn score_version_is_required_and_checked() {
    let mut record = serde_json::json!(ScoreRecord::default());
    record["version"] = "2".into();
    assert!(ScoreRecord::decode(&serde_json::to_vec(&record).unwrap()).is_none());
    record.as_object_mut().unwrap().remove("version");
    assert!(ScoreRecord::decode(&serde_json::to_vec(&record).unwrap()).is_none());
}
