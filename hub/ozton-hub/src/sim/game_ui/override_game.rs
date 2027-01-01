//! Native Override inspector. Selection edits a draft, never a live field command.
use gpui::{prelude::*, *};
use ozton_simulator::games::override_game::{
    controls::{loader_buttons_enabled, release_options, sync_pin},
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
mod stock {
    //! Pins are mutually exclusive. A cup can be added to either pin or loaded alone.
    use gpui::{prelude::*, *};
    use ozton_simulator::games::override_game::loaders::{Controls, DropPlan, Pin};

    use crate::{
        theme::{mono_font, ui_px, Palette},
        ui::Button,
        Form,
    };

    pub(super) fn picker(ui: &mut Form, plan: &mut DropPlan, c: &Controls) {
        ui.container(div().flex().gap_1().w_full().flex_wrap(), |ui| {
            for &(pin, count) in &c.pins {
                let selected = plan.pin == Some(pin);
                if item(ui, Some(pin), count, selected, plan.color_up) {
                    plan.select_pieces((!selected).then_some(pin), plan.cup);
                }
            }
            if item(ui, None, c.cups, plan.cup, plan.gray_up) {
                plan.select_pieces(plan.pin, !plan.cup);
            }
        });
    }

    fn item(ui: &mut Form, pin: Option<Pin>, count: u8, selected: bool, flipped: bool) -> bool {
        let p = ui.p;
        let name = pin.map_or("Cup", |pin| match pin {
            Pin::Red => "Red",
            Pin::Blue => "Blue",
            Pin::Yellow => "Yellow",
        });
        let kind = if selected {
            Button::Selected
        } else {
            Button::Secondary
        };
        let label = if pin.is_some() {
            format!("{name} pin")
        } else {
            name.into()
        };
        ui.button_action(name, |id, enabled| {
            kind.component(id, enabled, p)
                .toggled(selected)
                .accessibility_label(format!("{label}, {count} available"))
                .flex_1()
                .flex_col()
                .min_w(ui_px(48.))
                .px_0()
                .py_1()
                .gap_0p5()
                .text_size(ui_px(12.))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(piece(p, pin, selected && flipped))
                        .child(div().font_family(mono_font()).child(count.to_string())),
                )
                .child(name)
        })
    }

    fn piece(p: Palette, pin: Option<Pin>, flipped: bool) -> Div {
        let mut halves = match pin {
            Some(Pin::Red) => [p.yellow, p.red],
            Some(Pin::Blue) => [p.yellow, p.blue],
            Some(Pin::Yellow) => [p.yellow; 2],
            None => [p.panel, p.outline],
        };
        if flipped {
            halves.reverse();
        }
        div()
            .flex()
            .flex_col()
            .w(ui_px(if pin.is_some() { 8. } else { 14. }))
            .h(ui_px(20.))
            .rounded_sm()
            .overflow_hidden()
            .when(pin.is_none(), |el| el.border_1().border_color(p.outline))
            .children(halves.map(|ink| div().flex_1().bg(ink)))
    }
}

pub(super) fn show(ui: &mut Form, sidebar: &mut Sidebar) -> bool {
    let Ok(details) = Details::deserialize(&sidebar.score.state) else {
        return false;
    };
    let Some(status) = &details.loaders else {
        return false;
    };
    let mut plan = DropPlan::deserialize(&*sidebar.draft).unwrap_or_default();
    let original = plan;
    ui.section("Override", true, |ui| {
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
    if field_buttons {
        if c.lifts[index] != Lift::Auto && ui.button("Restore auto lift") {
            if let Ok(request) = c.lift(plan.loader, Lift::Auto) {
                send(request);
            }
        }
    } else {
        ui.segmented(|ui| {
            for lift in [Lift::Auto, Lift::Up, Lift::Down] {
                let request = c.lift(plan.loader, lift);
                if ui.enabled(request.is_ok(), |ui| {
                    ui.seg_button(format!("{lift:?}"), c.lifts[index] == lift)
                }) {
                    if let Ok(request) = request {
                        send(request);
                    }
                }
            }
        });
    }
    if let Ok(cancel) = c.cancel(plan.loader) {
        if ui.button(format!("Cancel {} pending", c.pending[index])) {
            send(cancel);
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
    let request = c.evaluate(*plan);
    let p = ui.p;
    let pressed = ui.enabled(request.is_ok(), |ui| {
        ui.button_action("drop", |id, enabled| {
            Button::Primary
                .component(id, enabled, p)
                .w_full()
                .child(format!("Drop × {}", plan.quantity))
        })
    });
    match request {
        Err(error) => ui.weak(error.to_string()),
        Ok(plan) if pressed => send(plan),
        _ => {}
    }
}
