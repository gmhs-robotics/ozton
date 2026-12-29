//! Host-provided widgets for live actions and behavior item editors.
use std::ops::RangeInclusive;

use serde_json::Value;

use crate::simulation::field::{Alliance, GamePieceSpec, ScoreRecord};

#[derive(Default)]
pub struct ScorePanel {
    pub rows: Vec<(&'static str, String)>,
    pub badges: Vec<(String, Option<Alliance>)>,
}
/// A live command at a field-space point in metres (right, forward, up).
pub struct FieldControl {
    pub id: &'static str,
    pub point_m: [f64; 3],
    pub label: String,
    pub readout: Option<String>,
    pub hint: String,
    pub payload: String,
}

pub struct Preview {
    pub pieces: Vec<GamePieceSpec>,
    pub score: ScoreRecord,
    pub clip_m: f32,
}
pub struct ItemNode {
    pub label: &'static str,
    pub adjustments: &'static [&'static str],
    pub west_side: fn(&str, &str, Option<&str>) -> bool,
    pub default_item: fn(bool) -> Value,
    /// Field zone and game item for a one-shot driver behavior.
    pub starter: fn(bool) -> (&'static str, Value),
    pub adjust: fn(&mut Value, &str),
    pub describe: fn(&Value) -> String,
    pub edit: fn(&mut dyn GameUi, &mut Value),
    pub validate: fn(&Value) -> Result<(), crate::simulation::GameError>,
    pub preview: fn(&Value, bool, f64) -> Option<Preview>,
}
pub trait GameUi {
    fn row(&mut self, body: &mut dyn FnMut(&mut dyn GameUi));
    fn scope(&mut self, key: &str, body: &mut dyn FnMut(&mut dyn GameUi));
    fn panel(&mut self, body: &mut dyn FnMut(&mut dyn GameUi));
    fn card_section(&mut self, title: &str, open: bool, body: &mut dyn FnMut(&mut dyn GameUi));
    fn label(&mut self, text: &str);
    fn weak(&mut self, text: &str);
    fn strong(&mut self, text: &str);
    fn error(&mut self, text: &str);
    fn toggle(&mut self, v: &mut bool, label: &str) -> bool;
    fn action(&mut self, enabled: bool, active: bool, label: &str) -> bool;
    fn number(&mut self, v: &mut f64, range: Option<RangeInclusive<f64>>, unit: &str);
    fn quantity(&mut self, v: &mut u8, range: Option<RangeInclusive<u8>>, unit: &str);
}
impl dyn GameUi + '_ {
    pub fn choice<T: PartialEq>(&mut self, current: &mut T, value: T, label: impl AsRef<str>) {
        if self.action(true, *current == value, label.as_ref()) {
            *current = value;
        }
    }
}
