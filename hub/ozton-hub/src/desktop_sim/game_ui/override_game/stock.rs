//! Pins are mutually exclusive. A cup can be added to either pin or loaded alone.
use gpui::{prelude::*, *};
use ozton_sim_core::games::override_game::loaders::{Controls, DropPlan, Pin};

use crate::{
    desktop_shell::controls::{toggled, Button},
    theme::{mono_font, ui_px, Palette},
    Form,
};

pub(super) fn picker(ui: &mut Form, plan: &mut DropPlan, c: &Controls) {
    ui.container(div().flex().gap_1().w_full().flex_wrap(), |ui| {
        for &(pin, count) in &c.pins {
            let selected = plan.pin == Some(pin);
            if item(ui, Some(pin), count, selected, plan.color_up) {
                plan.pin = (!selected).then_some(pin);
            }
        }
        if item(ui, None, c.cups, plan.cup, plan.gray_up) {
            plan.cup = !plan.cup;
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
    ui.custom_action(name, |id, enabled| {
        kind.render(id, enabled, p)
            .aria_toggled(toggled(selected))
            .aria_label(format!("{label}, {count} available"))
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
