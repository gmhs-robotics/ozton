//! Native Override inspector. Selection edits a draft, never a live field command.
use gpui::{prelude::*, *};
use ozton_simulator::games::override_game::{
    controls::{drop_blocker, loader_buttons_enabled, release_options, sync_pin},
    loaders::{Controls, DropPlan, Entry, Lift, Loader},
    wire::Details,
};
use serde::Deserialize;

use super::{Form, Sidebar};
use crate::{
    theme::{mono_font, ui_px},
    ui::Button,
};

mod field;
mod stock;

pub(super) fn show(ui: &mut Form, sidebar: &mut Sidebar) -> bool {
    let Ok(details) = Details::deserialize(&sidebar.score.state) else {
        return false;
    };
    let Some(status) = &details.loaders else {
        return false;
    };
    let mut plan = DropPlan::deserialize(&*sidebar.draft).unwrap_or_default();
    let original = plan;
    ui.card_section("Override", true, |ui| {
        ui.row(|ui| {
            ui.weak("Placed");
            ui.label("Pins");
            ui.monospace(details.placed_pins);
            ui.label("Cups");
            ui.monospace(details.placed_cups);
        });
        field::map(
            ui,
            &details,
            status,
            &mut plan.loader,
            sidebar.game.half_extents_m(),
        );
        let Some(c) = &status.controls else {
            ui.weak("Match loading is closed this period.");
            return;
        };
        sync_pin(&mut plan, c);
        let height = status.height(!c.west, plan.loader == Loader::North);
        ui.row(|ui| {
            let team = if c.west { "Red" } else { "Blue" };
            ui.strong(format!("{team} {:?} loader", plan.loader));
            ui.push(
                div()
                    .flex_1()
                    .min_w(ui_px(52.))
                    .text_right()
                    .font_family(mono_font())
                    .text_size(ui_px(13.))
                    .child(format!("{:.0} mm", height.max(0.) * 1000.)),
            );
        });
        let field_buttons = sidebar.viewport_controls && loader_buttons_enabled(sidebar.settings);
        editor(ui, &mut plan, c, field_buttons, |request| {
            (sidebar.send)(serde_json::json!(request).to_string());
        });
    });
    if original != plan {
        *sidebar.draft = serde_json::json!(plan);
    }
    sidebar.game.field_settings(ui, sidebar.settings);
    true
}

fn editor(
    ui: &mut Form,
    plan: &mut DropPlan,
    c: &Controls,
    field_buttons: bool,
    send: impl Fn(DropPlan),
) {
    let index = plan.loader as usize;
    let station = DropPlan {
        loader: plan.loader,
        ..Default::default()
    };
    if field_buttons {
        if c.lifts[index] != Lift::Auto && ui.button("Restore auto lift") {
            send(DropPlan {
                lift: Some(Lift::Auto),
                ..station
            });
        }
    } else {
        ui.segmented(|ui| {
            for lift in [Lift::Auto, Lift::Up, Lift::Down] {
                if ui.seg_button(format!("{lift:?}"), c.lifts[index] == lift) {
                    send(DropPlan {
                        lift: Some(lift),
                        ..station
                    });
                }
            }
        });
    }
    if c.pending[index] > 0 {
        if ui.button(format!("Cancel {} pending", c.pending[index])) {
            send(DropPlan {
                cancel: true,
                ..station
            });
        }
        return;
    }
    ui.separator();
    ui.strong("Match loads");
    stock::picker(ui, plan, c);
    ui.segmented(|ui| {
        ui.seg(&mut plan.entry, Entry::Top, "Top");
        ui.seg(&mut plan.entry, Entry::Back, "Side gap");
    });
    release_options(ui, plan, c);
    let reason = drop_blocker(plan, c);
    let p = ui.p;
    let pressed = ui.enabled(reason.is_none(), |ui| {
        ui.button_action("drop", |id, enabled| {
            Button::Primary
                .component(id, enabled, p)
                .w_full()
                .child(format!("Drop × {}", plan.quantity))
        })
    });
    if let Some(reason) = reason {
        ui.weak(reason);
    } else if pressed {
        send(*plan);
    }
}
