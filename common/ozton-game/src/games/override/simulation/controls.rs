//! Override controls. The simulator owns the inventory and all motion.
pub(super) use super::loaders::DropPlan;
use super::loaders::{Entry, Flight, Lift, Loader, Pin, Status};
use crate::simulation::games::GameUi;

pub(super) fn controls(ui: &mut dyn GameUi, p: &mut DropPlan, s: &Status, send: impl Fn(DropPlan)) {
    let Some(c) = &s.controls else { return };
    if p.pin.is_some() && !c.pins.iter().any(|(pin, _)| Some(*pin) == p.pin) {
        p.pin = None;
    }
    ui.panel(&mut |ui| {
        ui.strong(if c.west {
            "Red match loaders"
        } else {
            "Blue match loaders"
        });
        ui.row(&mut |ui| {
            for loader in [Loader::North, Loader::South] {
                let height = s.height(!c.west, loader == Loader::North) * 1000.;
                ui.choice(&mut p.loader, loader, format!("{loader:?}"));
                ui.weak(&format!("{:.0} mm", height.max(0.)));
            }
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
        ui.row(&mut |ui| {
            ui.choice(&mut p.pin, None, "No pin");
            for &(pin, n) in &c.pins {
                ui.choice(&mut p.pin, Some(pin), format!("{pin:?} ({n})"));
            }
        });
        ui.toggle(&mut p.cup, &format!("Cup ({})", c.cups));
        ui.row(&mut |ui| {
            ui.choice(&mut p.entry, Entry::Top, "Top");
            ui.choice(&mut p.entry, Entry::Back, "Raised side gap");
        });
        if let Some(pin) = p.pin.filter(|pin| *pin != Pin::Yellow) {
            ui.toggle(&mut p.color_up, &format!("{pin:?} end up"));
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
        if ui.action(!blocked && p.quantity <= max, false, &label) {
            send(*p);
        }
    });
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
