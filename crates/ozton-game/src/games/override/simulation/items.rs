use super::{
    controls::pose,
    loaders::{DropPlan, Entry, Loader, Pin, Status},
    wire::ScoreBreakdown,
};
use crate::{
    catalog::loader,
    simulation::games::{GameUi, ItemNode, Preview},
};
pub(super) static NODE: ItemNode = ItemNode {
    label: "Stack",
    adjustments: &["Pin", "Cup", "Flip", "Swap"],
    west_side: |field, route, alliance| {
        field == super::SKILLS.id
            || alliance.map_or_else(
                || route.to_ascii_lowercase().contains("red"),
                |team| team == "red",
            )
    },
    default_item,
    starter: |west| {
        use crate::override_game::LoaderId;
        let station = if west {
            LoaderId::WestNorth
        } else {
            LoaderId::EastNorth
        };
        (
            station.zone_id(),
            serde_json::json!(DropPlan::side_feed(west)),
        )
    },
    adjust: adjust_stack,
    describe: stack_label,
    edit: sequence_item,
    validate: |item| {
        let plan: DropPlan = serde_json::from_value(item.clone())?;
        if !plan.cup && plan.pin.is_none() {
            return Err("Choose a pin or a cup.".into());
        }
        plan.validate_pose()
    },
    preview: |item, west, height| {
        let plan: DropPlan = serde_json::from_value(item.clone()).ok()?;
        let status = Status {
            heights_m: [loader::STROKE; 4],
            controls: None,
        };
        let score = ScoreBreakdown {
            details: super::wire::Details {
                loaders: Some(status),
                ..Default::default()
            },
            ..Default::default()
        };
        Some(Preview {
            pieces: plan.raised_preview(west, height).pieces,
            score: score.into(),
            clip_m: loader::HALF_WIDTH as f32,
        })
    },
};
pub(super) fn default_item(west: bool) -> serde_json::Value {
    serde_json::json!({"pin": if west { "red" } else { "blue" }})
}
pub(super) fn sequence_item(ui: &mut dyn GameUi, value: &mut serde_json::Value) {
    let Ok(mut plan) = serde_json::from_value::<DropPlan>(value.clone()) else {
        ui.error("Invalid Override load");
        return;
    };
    let original = plan;
    ui.row(&mut |ui| {
        for end in [Loader::North, Loader::South] {
            ui.choice(&mut plan.loader, end, format!("{end:?}"));
        }
    });
    ui.row(&mut |ui| {
        ui.choice(&mut plan.pin, None, "No pin");
        for pin in [Pin::Red, Pin::Blue, Pin::Yellow] {
            ui.choice(&mut plan.pin, Some(pin), format!("{pin:?}"));
        }
    });
    if plan.pin.is_none() && original.pin.is_some() {
        plan.cup = true;
    }
    if ui.toggle(&mut plan.cup, "Cup") && !plan.cup && plan.pin.is_none() {
        plan.pin = Some(Pin::Red);
    }
    ui.toggle(&mut plan.color_up, "Color up");
    ui.toggle(&mut plan.gray_up, "Gray up");
    drop_order(ui, &mut plan);
    ui.row(&mut |ui| {
        ui.choice(&mut plan.entry, Entry::Top, "Top");
        ui.choice(&mut plan.entry, Entry::Back, "Raised side gap");
    });
    pose(ui, &mut plan);
    for (name, offset) in [
        ("Cup offset", plan.cup.then_some(&mut plan.cup_offset_m)),
        ("Pin offset", plan.pin.map(|_| &mut plan.pin_offset_m)),
    ] {
        if let Some(offset) = offset {
            ui.scope(name, &mut |ui| piece_offset(ui, name, offset));
        }
    }
    if let Err(error) = plan.validate_pose() {
        ui.error(&error.to_string());
    }
    if original != plan {
        *value = serde_json::json!(plan);
    }
}

pub(super) fn piece_offset(ui: &mut dyn GameUi, name: &str, offset: &mut [f64; 3]) {
    ui.strong(name);
    for (axis, value) in ["Inward", "North", "Up"].into_iter().zip(offset) {
        ui.row(&mut |ui| {
            ui.label(axis);
            ui.number(value, None, "m");
        });
    }
}

pub(crate) fn stack_label(item: &serde_json::Value) -> String {
    let Ok(p) = serde_json::from_value::<DropPlan>(item.clone()) else {
        return "Invalid load".into();
    };
    let pin = p
        .pin
        .map(|v| format!("{v:?} {}", if p.color_up { "↑" } else { "↓" }));
    let cup = p
        .cup
        .then(|| format!("Cup {}", if p.gray_up { "↑" } else { "↓" }));
    let order = if p.pin_below { [pin, cup] } else { [cup, pin] };
    order.into_iter().flatten().collect::<Vec<_>>().join(" → ")
}

pub(super) fn adjust_stack(item: &mut serde_json::Value, action: &str) {
    let Ok(mut p) = serde_json::from_value::<DropPlan>(item.clone()) else {
        return;
    };
    match action {
        "Pin" => {
            p.pin = match p.pin {
                Some(Pin::Red) => Some(Pin::Blue),
                Some(Pin::Blue) => Some(Pin::Yellow),
                Some(Pin::Yellow) if p.cup => None,
                _ => Some(Pin::Red),
            }
        }
        "Cup" => {
            p.cup = !p.cup;
            if !p.cup && p.pin.is_none() {
                p.pin = Some(Pin::Red);
            }
        }
        "Flip" => {
            p.color_up = !p.color_up;
            p.gray_up = !p.gray_up;
        }
        "Swap" => p.pin_below = !p.pin_below,
        _ => return,
    }
    *item = serde_json::json!(p);
}

pub(super) fn drop_order(ui: &mut dyn GameUi, plan: &mut DropPlan) {
    if plan.pin.is_some() && plan.cup {
        ui.label("Drop order · first → last");
        ui.row(&mut |ui| {
            ui.choice(&mut plan.pin_below, true, "Pin → Cup");
            ui.choice(&mut plan.pin_below, false, "Cup → Pin");
        });
    }
}
