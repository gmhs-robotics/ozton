//! Override controls. The simulator owns the inventory and all motion.
pub(super) use ozton_sim_core::games::override_game::loaders::DropPlan;
use ozton_sim_core::games::override_game::loaders::{Entry, Flight, Lift, Loader, Pin, Status};

use super::Form;

pub(super) fn controls(ui: &mut Form, p: &mut DropPlan, s: &Status, send: impl Fn(DropPlan)) {
    let Some(c) = &s.controls else { return };
    if p.pin.is_some() && !c.pins.iter().any(|(pin, _)| Some(*pin) == p.pin) {
        p.pin = None;
    }
    ui.panel(|ui| {
        ui.strong(if c.west {
            "Red match loaders"
        } else {
            "Blue match loaders"
        });
        ui.row(|ui| {
            for loader in [Loader::North, Loader::South] {
                let height = s.height(!c.west, loader == Loader::North) * 1000.;
                ui.choice(&mut p.loader, loader, format!("{loader:?}"));
                ui.weak(format!("{:.0} mm", height.max(0.)));
            }
        });
        let i = p.loader as usize;
        let station = DropPlan {
            loader: p.loader,
            ..Default::default()
        };
        ui.row(|ui| {
            for lift in [Lift::Auto, Lift::Up, Lift::Down] {
                if ui.action(true, c.lifts[i] == lift, format!("{lift:?}")) {
                    send(DropPlan {
                        lift: Some(lift),
                        ..station
                    });
                }
            }
        });
        if c.pending[i] > 0 {
            if ui.button(format!("Cancel {} pending", c.pending[i])) {
                send(DropPlan {
                    cancel: true,
                    ..station
                });
            }
            return;
        }
        ui.row(|ui| {
            ui.choice(&mut p.pin, None, "No pin");
            for &(pin, n) in &c.pins {
                ui.choice(&mut p.pin, Some(pin), format!("{pin:?} ({n})"));
            }
        });
        ui.toggle(&mut p.cup, format!("Cup ({})", c.cups));
        ui.row(|ui| {
            ui.choice(&mut p.entry, Entry::Top, "Top");
            ui.choice(&mut p.entry, Entry::Back, "Raised side gap");
        });
        if let Some(pin) = p.pin.filter(|pin| *pin != Pin::Yellow) {
            ui.toggle(&mut p.color_up, format!("{pin:?} end up"));
        }
        if p.cup {
            ui.toggle(&mut p.gray_up, "Gray end up");
        }
        if p.cup && p.pin.is_some() {
            ui.toggle(&mut p.pin_below, "Pin below cup");
        }
        let stock = c
            .pins
            .iter()
            .find(|(pin, _)| Some(*pin) == p.pin)
            .map_or(u8::MAX, |(_, n)| *n);
        let max = if p.cup {
            stock.min(c.cups)
        } else if p.pin.is_some() {
            stock
        } else {
            0
        };
        ui.row(|ui| {
            ui.label("Quantity");
            ui.number(&mut p.quantity, Some(1..=u8::MAX), "×");
        });
        if p.quantity > 1 {
            ui.row(|ui| {
                ui.label("Interval");
                ui.number(&mut p.interval_s, Some(0.05..=60.), "s");
            });
        }
        ui.card_section("Release pose and curve", false, |ui| pose(ui, p));
        let blocked = p.entry == Entry::Back && c.lifts[i] == Lift::Down;
        let label = if blocked {
            "Select Auto or Up".to_string()
        } else if max == 0 {
            "Select available stock".into()
        } else if p.quantity > max {
            format!("Only {max} available")
        } else {
            format!("Drop × {}", p.quantity)
        };
        if ui.enabled_action(!blocked && p.quantity <= max, label) {
            send(*p);
        }
    });
}

fn pose(ui: &mut Form, p: &mut DropPlan) {
    for (name, v) in [
        ("Yaw", &mut p.yaw_deg),
        ("Tilt", &mut p.tilt_deg),
        ("Roll", &mut p.roll_deg),
    ] {
        ui.row(|ui| {
            ui.label(name);
            ui.number(v, Some(-360.0..=360.0), "°");
        });
    }
    use ozton_sim_core::engineering::loader;
    let depth = loader::X - loader::FRONT;
    for (name, v, limit) in [
        ("Inward offset", &mut p.inward_m, depth),
        ("North offset", &mut p.north_m, loader::HALF_WIDTH),
    ] {
        ui.row(|ui| {
            ui.label(name);
            ui.number(v, Some(-limit..=limit), "m");
        });
    }
    ui.row(|ui| {
        ui.label("Height above lip");
        ui.number(&mut p.up_m, Some(0. ..=loader::STROKE), "m");
    });
    let mut curve = p.curve.is_some();
    if ui.toggle(&mut curve, "Aim a free-fall curve") {
        p.curve = curve.then_some(Flight {
            time_s: 0.1,
            inward_m: 0.,
            north_m: 0.,
            down_m: 0.05,
        });
    }
    if let Some(f) = &mut p.curve {
        ui.weak("Target from release, before contact. Maximum release speed 1 m/s.");
        ui.row(|ui| {
            ui.label("Time");
            ui.number(&mut f.time_s, Some(0.01..=1.), "s");
        });
        for (name, v) in [
            ("Inward", &mut f.inward_m),
            ("North", &mut f.north_m),
            ("Down", &mut f.down_m),
        ] {
            ui.row(|ui| {
                ui.label(name);
                ui.number(v, None, "m");
            });
        }
    }
}

pub(super) fn default_item(west: bool) -> serde_json::Value {
    serde_json::json!({"pin": if west { "red" } else { "blue" }})
}
pub(super) fn sequence_item(ui: &mut Form, value: &mut serde_json::Value) {
    let Ok(mut plan) = serde_json::from_value::<DropPlan>(value.clone()) else {
        ui.colored_label(ui.p.danger, "Invalid Override load");
        return;
    };
    let original = plan;
    ui.row(|ui| {
        for end in [Loader::North, Loader::South] {
            ui.choice(&mut plan.loader, end, format!("{end:?}"));
        }
    });
    ui.row(|ui| {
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
    ui.toggle(&mut plan.pin_below, "Pin below cup");
    ui.row(|ui| {
        ui.choice(&mut plan.entry, Entry::Top, "Top");
        ui.choice(&mut plan.entry, Entry::Back, "Raised side gap");
    });
    pose(ui, &mut plan);
    for (name, offset) in [
        ("Cup offset", plan.cup.then_some(&mut plan.cup_offset_m)),
        ("Pin offset", plan.pin.map(|_| &mut plan.pin_offset_m)),
    ] {
        if let Some(offset) = offset {
            ui.scope(name, |ui| piece_offset(ui, name, offset));
        }
    }
    if let Err(error) = plan.validate_pose() {
        ui.colored_label(ui.p.danger, error);
    }
    if original != plan {
        *value = serde_json::json!(plan)
    }
}

fn piece_offset(ui: &mut Form, name: &str, offset: &mut [f64; 3]) {
    ui.strong(name);
    for (axis, value) in ["Inward", "North", "Up"].into_iter().zip(offset) {
        ui.row(|ui| {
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
    let order = if p.pin_below { [cup, pin] } else { [pin, cup] };
    order.into_iter().flatten().collect::<Vec<_>>().join(" / ")
}

pub(super) fn adjust_stack(
    item: &mut serde_json::Value,
    action: super::behaviors::graph::Adjustment,
) {
    use super::behaviors::graph::Adjustment as A;
    let Ok(mut p) = serde_json::from_value::<DropPlan>(item.clone()) else {
        return;
    };
    match action {
        A::Pin => {
            p.pin = match p.pin {
                Some(Pin::Red) => Some(Pin::Blue),
                Some(Pin::Blue) => Some(Pin::Yellow),
                Some(Pin::Yellow) if p.cup => None,
                _ => Some(Pin::Red),
            }
        }
        A::Cup => {
            p.cup = !p.cup;
            if !p.cup && p.pin.is_none() {
                p.pin = Some(Pin::Red)
            }
        }
        A::Flip => {
            p.color_up = !p.color_up;
            p.gray_up = !p.gray_up;
        }
        A::Swap => p.pin_below = !p.pin_below,
        _ => return,
    }
    *item = serde_json::json!(p);
}
