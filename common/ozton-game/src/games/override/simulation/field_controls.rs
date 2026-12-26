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

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::{super::loaders::Controls, *};

    fn state(west: bool) -> Value {
        json!({"loaders": Status {
            heights_m: [0.021,0.031,0.041,0.051],
            controls: Some(Controls { west, lifts: [Lift::Down, Lift::Up], pending:[0;2], pins:vec![], cups:0 })
        }})
    }

    #[test]
    fn buttons_reverse_only_the_selected_alliance_slide_without_releasing_stock() {
        for (west, pair, heights) in [
            (
                true,
                [LoaderId::WestNorth, LoaderId::WestSouth],
                [0.031, 0.021],
            ),
            (
                false,
                [LoaderId::EastNorth, LoaderId::EastSouth],
                [0.051, 0.041],
            ),
        ] {
            let controls = buttons(&state(west), &Value::Null);
            assert_eq!(controls.len(), 2);
            for (i, (loader, lift)) in [(Loader::North, Lift::Down), (Loader::South, Lift::Up)]
                .into_iter()
                .enumerate()
            {
                let [x, y] = pair[i].center_m();
                assert_eq!(controls[i].point_m, [x, y, loader::TOP + heights[i]]);
                assert_eq!(controls[i].id, pair[i].zone_id());
                let plan: DropPlan = serde_json::from_str(&controls[i].payload).unwrap();
                assert_eq!(
                    plan,
                    DropPlan {
                        loader,
                        lift: Some(lift),
                        ..Default::default()
                    }
                );
            }
        }
    }

    #[test]
    fn availability_and_display_are_independent_of_stock() {
        let mut s = state(true);
        s["loaders"]["controls"]["lifts"] = json!(["auto", "auto"]);
        s["loaders"]["heights_m"][1] = json!(loader::STROKE);
        let controls = buttons(&s, &json!({"height":false}));
        assert_eq!(controls[0].label, "Lower north");
        assert!(controls[0].readout.is_none());
        assert_eq!(controls[1].label, "Raise south");
        assert!(buttons(&s, &json!({"buttons":false})).is_empty());
        s["loaders"]["controls"] = Value::Null;
        assert!(buttons(&s, &Value::Null).is_empty());
        assert!(buttons(&Value::Null, &Value::Null).is_empty());
    }
}
