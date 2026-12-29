use gpui::prelude::*;
use ozton_robot_model::{
    components::mechanical::cable::{Cable, Pulley, Rope},
    CadConstraints,
};

use super::pick;
use crate::Form;

fn quantity(ui: &mut Form, label: &str, value: &mut f64, scale: f64, unit: &str) {
    ui.scope(label, |ui| {
        ui.row(|ui| {
            ui.label(label);
            let mut display = *value * scale;
            if ui.number(&mut display, None, unit) {
                *value = display / scale;
            }
        })
    });
}

pub(super) fn millimeters(ui: &mut Form, label: &str, value: &mut f64) {
    quantity(ui, label, value, 1000.0, "mm");
}

fn optional<T: Default>(ui: &mut Form, label: &str, value: &mut Option<T>) {
    let mut enabled = value.is_some();
    if ui.toggle(&mut enabled, label) {
        *value = enabled.then(T::default);
    }
}

pub(super) fn route(ui: &mut Form, cad: &CadConstraints, line: &mut Cable, query: &mut String) {
    material(ui, &mut line.rope, query);
    ui.separator();
    ui.strong("Route");
    let points = &cad.connectors;
    let before = line.start.clone();
    pick(ui, points, "Start", &mut line.start);
    if before != line.start {
        line.start_tie = None;
    }
    optional(ui, "Wind on a drum", &mut line.winch);
    if let Some(w) = &mut line.winch {
        let current = cad
            .joints
            .iter()
            .find(|j| j.id == w.joint)
            .map_or("Choose joint", |j| &j.name);
        ui.menu(format!("Drum · {current}"), |ui| {
            for j in &cad.joints {
                ui.choice(&mut w.joint, j.id.clone(), &j.name);
            }
        });
        millimeters(ui, "Drum radius", &mut w.radius_m);
        ui.toggle(&mut w.reverse, "Wind on negative rotation");
    }
    if line.selected_only {
        for (i, id) in line.spacers.iter_mut().enumerate() {
            let before = id.clone();
            pick(ui, points, &format!("Spacer {}", i + 1), id);
            if *id != before {
                for pulley in &mut line.pulleys {
                    if pulley.entry == before {
                        pulley.entry = id.clone();
                    }
                }
            }
        }
        let before = line.end.clone();
        pick(ui, points, "End", &mut line.end);
        if before != line.end {
            line.end_tie = None;
        }

        return;
    }
    let mut remove = None;
    let mut earlier = None;
    for (i, p) in line.pulleys.iter_mut().enumerate() {
        ui.scope(("pulley", i), |ui| {
            ui.row(|ui| {
                ui.strong(format!("Pulley {}", i + 1));
                if i > 0 && ui.button("Move up") {
                    earlier = Some(i);
                }
                if ui.button("Remove") {
                    remove = Some(i);
                }
            });
            pick(ui, points, "Entry", &mut p.entry);
            optional(ui, "Fixed wrap", &mut p.exit);
            if let Some(exit) = &mut p.exit {
                pick(ui, points, "Exit", exit);
                millimeters(ui, "Arc length", &mut p.wrap_m);
            } else {
                p.wrap_m = 0.0;
            }
            optional(ui, "Can fall off when slack", &mut p.release);
            if let Some(r) = &mut p.release {
                millimeters(ui, "Release slack", &mut r.slack_m);
                quantity(ui, "Time above threshold", &mut r.duration_s, 1000.0, "ms");
            }
        });
    }
    if let Some(i) = remove {
        line.pulleys.remove(i);
    } else if let Some(i) = earlier {
        line.pulleys.swap(i, i - 1);
    }
    if ui.button("Add pulley") {
        line.pulleys.push(Pulley::default());
    }
    let before = line.end.clone();
    pick(ui, points, "End", &mut line.end);
    if before != line.end {
        line.end_tie = None;
    }
}

fn material(ui: &mut Form, rope: &mut Rope, query: &mut String) {
    const NAME: &str = "80 lb monofilament";
    ui.text(query, "Search string type…");
    let imported = *rope != Rope::Monofilament80lb;
    if imported {
        ui.weak("Imported material retained until you select a replacement.");
    }
    if !matches_material(query) {
        ui.weak("No matches. Material unchanged.");
        return;
    }
    let p = ui.p;
    let (diameter, _, force) = Rope::Monofilament80lb.properties();
    if ui.custom_action(NAME, |id, _| {
        gpui::div()
            .id(id)
            .w_full()
            .px_2()
            .py_1()
            .rounded_md()
            .cursor_pointer()
            .hover(|s| s.bg(p.panel))
            .flex()
            .flex_col()
            .child(
                gpui::div()
                    .text_color(if imported { p.text } else { p.accent })
                    .child(NAME),
            )
            .child(gpui::div().text_color(p.dim).child(format!(
                "{:.3} mm nylon · {force:.0} N rated",
                diameter * 1000.
            )))
    }) {
        *rope = Rope::Monofilament80lb;
        query.clear();
    }
}

fn matches_material(query: &str) -> bool {
    query
        .to_lowercase()
        .split_whitespace()
        .all(|word| "80lb monofilament nylon".contains(word))
}

#[test]
fn search_by_rating_or_name() {
    for query in ["", "80 lb", "80LB mono", "nylon"] {
        assert!(matches_material(query));
    }
    assert!(!matches_material("custom"));
}
