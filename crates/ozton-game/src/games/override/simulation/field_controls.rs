use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::loaders::{DropPlan, Lift, Loader, Status};
use crate::{
    catalog::loader,
    override_game::LoaderId,
    simulation::games::{FieldControl, GameUi},
};

#[derive(Deserialize, Serialize)]
#[serde(default)]
struct Settings {
    buttons: bool,
    height: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            buttons: true,
            height: true,
        }
    }
}

pub(super) fn settings(ui: &mut dyn GameUi, value: &mut Value) {
    ui.card_section("Field display", false, &mut |ui| {
        let mut options = Settings::deserialize(&*value).unwrap_or_default();
        let mut changed = ui.toggle(&mut options.buttons, "Loader buttons");
        if options.buttons {
            changed |= ui.toggle(&mut options.height, "Measured height");
        }
        if changed {
            *value = serde_json::json!(options);
        }
    });
}

pub fn loader_buttons_enabled(settings: &Value) -> bool {
    Settings::deserialize(settings).unwrap_or_default().buttons
}

pub(super) fn buttons(state: &Value, settings: &Value) -> Vec<FieldControl> {
    let options = Settings::deserialize(settings).unwrap_or_default();
    if !options.buttons {
        return Vec::new();
    }
    let Some(status) = state
        .get("loaders")
        .and_then(|v| Status::deserialize(v).ok())
    else {
        return Vec::new();
    };
    let Some(c) = &status.controls else {
        return Vec::new();
    };
    let stations = if c.west {
        [LoaderId::WestNorth, LoaderId::WestSouth]
    } else {
        [LoaderId::EastNorth, LoaderId::EastSouth]
    };
    [Loader::North, Loader::South]
        .into_iter()
        .zip(stations)
        .map(|(end, station)| {
            let [x, y] = station.center_m();
            let height = status.height(!c.west, end == Loader::North);
            let current = c.lifts[end as usize];
            // Manual commands reverse the target even if the slide is still in motion.
            let raised =
                current == Lift::Up || current == Lift::Auto && height > loader::STROKE / 2.;
            let (action, next) = if raised {
                ("Lower", Lift::Down)
            } else {
                ("Raise", Lift::Up)
            };
            let plan = DropPlan {
                loader: end,
                lift: Some(next),
                ..Default::default()
            };
            let mm = height.max(0.) * 1000.;
            FieldControl {
                id: station.zone_id(),
                point_m: [x, y, loader::TOP + height],
                label: format!(
                    "{action} {}",
                    match end {
                        Loader::North => "north",
                        Loader::South => "south",
                    }
                ),
                readout: options.height.then(|| format!("{mm:.0} mm")),
                hint: "Choose Restore auto lift in the Override panel to resume automatic motion."
                    .into(),
                payload: serde_json::json!(plan).to_string(),
            }
        })
        .collect()
}
