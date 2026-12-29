//! Override controls. The simulator owns the inventory and all motion.
pub use super::field_controls::loader_buttons_enabled;
pub(super) use super::loaders::DropPlan;
use super::loaders::{Controls, Entry, Flight, Lift, Loader, Pin, Status};
use crate::simulation::games::GameUi;

pub(super) fn controls(ui: &mut dyn GameUi, p: &mut DropPlan, s: &Status, send: impl Fn(DropPlan)) {
    let Some(c) = &s.controls else { return };
    sync_pin(p, c);
    ui.panel(&mut |ui| {
        ui.strong(if c.west {
            "Red match loaders"
        } else {
            "Blue match loaders"
        });
        ui.row(&mut |ui| {
            for loader in [Loader::North, Loader::South] {
                ui.choice(&mut p.loader, loader, format!("{loader:?}"));
            }
            let height = s.height(!c.west, p.loader == Loader::North) * 1000.;
            ui.weak(&format!("{:.0} mm", height.max(0.)));
        });
        let i = p.loader as usize;
        let station = DropPlan {
            loader: p.loader,
            ..Default::default()
        };
        ui.row(&mut |ui| {
            for lift in [Lift::Auto, Lift::Up, Lift::Down] {
                if ui.action(true, c.lifts[i] == lift, &format!("{lift:?}")) {
                    send(DropPlan {
                        lift: Some(lift),
                        ..station
                    });
                }
            }
        });
        if c.pending[i] > 0 {
            if ui.action(true, false, &format!("Cancel {} pending", c.pending[i])) {
                send(DropPlan {
                    cancel: true,
                    ..station
                });
            }
            return;
        }
        let mut pin = p.pin;
        let mut cup = p.cup;
        ui.row(&mut |ui| {
            ui.choice(&mut pin, None, "No pin");
            for &(color, n) in &c.pins {
                ui.choice(&mut pin, Some(color), format!("{color:?} ({n})"));
            }
        });
        ui.toggle(&mut cup, &format!("Cup ({})", c.cups));
        p.select_pieces(pin, cup);
        ui.row(&mut |ui| {
            ui.choice(&mut p.entry, Entry::Top, "Top");
            ui.choice(&mut p.entry, Entry::Back, "Raised side gap");
        });
        release_options(ui, p, c);
        let blocked = drop_blocker(p, c);
        let enabled = blocked.is_none();
        let label = blocked.unwrap_or_else(|| format!("Drop × {}", p.quantity));
        if ui.action(enabled, false, &label) {
            send(*p);
        }
    });
}

/// Clear a pin type absent from this alliance or format. Keep depleted types visible.
pub fn sync_pin(p: &mut DropPlan, c: &Controls) {
    if p.pin.is_some() && !c.pins.iter().any(|(pin, _)| Some(*pin) == p.pin) {
        p.pin = None;
    }
}

/// Both the native sidebar and fallback editor use the same release limits.
pub fn drop_blocker(p: &DropPlan, c: &Controls) -> Option<String> {
    if p.entry == Entry::Back && c.lifts[p.loader as usize] == Lift::Down {
        return Some("Select Auto or Up for side loading".into());
    }
    let pins = p.pin.map(|pin| {
        c.pins
            .iter()
            .find(|(candidate, _)| *candidate == pin)
            .map_or(0, |(_, n)| *n)
    });
    let available = match (pins, p.cup) {
        (Some(n), true) => n.min(c.cups),
        (Some(n), false) => n,
        (None, true) => c.cups,
        (None, false) => return Some("Select a pin or cup".into()),
    };
    (p.quantity > available).then(|| format!("Only {available} available"))
}

pub fn release_options(ui: &mut dyn GameUi, p: &mut DropPlan, c: &Controls) {
    if ui.action(true, false, "Pin-first side throw") {
        let preset = DropPlan::side_feed(c.west);
        *p = DropPlan {
            loader: p.loader,
            pin: p.pin.or(preset.pin),
            color_up: p.color_up,
            gray_up: p.gray_up,
            ..preset
        };
    }
    if let Some(pin) = p.pin.filter(|pin| *pin != Pin::Yellow) {
        ui.toggle(&mut p.color_up, &format!("{pin:?} end up"));
    }
    if p.cup {
        ui.toggle(&mut p.gray_up, "Gray end up");
    }
    super::items::drop_order(ui, p);
    ui.row(&mut |ui| {
        ui.label("Quantity");
        ui.quantity(&mut p.quantity, Some(1..=u8::MAX), "×");
    });
    if p.quantity > 1 {
        ui.row(&mut |ui| {
            ui.label("Interval");
            ui.number(&mut p.interval_s, Some(0.05..=60.), "s");
        });
    }
    ui.card_section("Release pose and curve", false, &mut |ui| pose(ui, p));
}

pub(super) fn pose(ui: &mut dyn GameUi, p: &mut DropPlan) {
    for (name, v) in [
        ("Yaw", &mut p.yaw_deg),
        ("Tilt", &mut p.tilt_deg),
        ("Roll", &mut p.roll_deg),
    ] {
        ui.row(&mut |ui| {
            ui.label(name);
            ui.number(v, Some(-360.0..=360.0), "°");
        });
    }
    use crate::catalog::loader;
    let depth = loader::X - loader::FRONT;
    for (name, v, limit) in [
        ("Inward offset", &mut p.inward_m, depth),
        ("North offset", &mut p.north_m, loader::HALF_WIDTH),
    ] {
        ui.row(&mut |ui| {
            ui.label(name);
            ui.number(v, Some(-limit..=limit), "m");
        });
    }
    ui.row(&mut |ui| {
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
        ui.row(&mut |ui| {
            ui.label("Time");
            ui.number(&mut f.time_s, Some(0.01..=1.), "s");
        });
        for (name, v) in [
            ("Inward", &mut f.inward_m),
            ("North", &mut f.north_m),
            ("Down", &mut f.down_m),
        ] {
            ui.row(&mut |ui| {
                ui.label(name);
                ui.number(v, None, "m");
            });
        }
    }
}
