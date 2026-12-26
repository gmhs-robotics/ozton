//! A single HID destination follows Field focus. Serial firmware operations are independent.
use gpui_component::button::Button;

use super::*;
use crate::{
    shell::{context_menus::toggle, popup_menus::popup_button},
    ui,
};

impl Hub {
    pub(super) fn simulator_inputs(&self, p: Palette, cx: &Context<Self>) -> Div {
        let model = &self.model;
        let target = model.controller_target();
        let mut panel = div()
            .flex()
            .flex_col()
            .gap_2()
            .text_size(ui_px(13.))
            .child(
                div()
                    .font_weight(FontWeight::SEMIBOLD)
                    .child("Simulator input"),
            )
            .child(div().text_color(p.muted).child(model.gamepads.status()));
        let mut destinations = div().flex().flex_col().gap_1();
        let mut any = false;
        for tab in &model.field.tabs {
            let Source::Simulation(sim) = &tab.source else {
                continue;
            };
            any = true;
            let id = tab.id;
            let selected = target == Some(id);
            let mode = if sim.is_driver_active() {
                "Driver"
            } else if sim.running() {
                "Not driving"
            } else {
                "Stopped"
            };
            destinations = destinations.child(
                div()
                    .id(("input-target", id))
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_2()
                    .py_1p5()
                    .rounded_md()
                    .map(|el| ui::interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(selected)
                    .when(selected, |el| el.bg(p.raised))
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(
                        if selected { "check" } else { "sim" },
                        if selected { p.accent } else { p.dim },
                    ))
                    .when(tab.detached, |row| row.child(icon("popout", p.muted)))
                    .child(div().flex_1().min_w_0().truncate().child(tab.title()))
                    .child(div().text_color(p.muted).child(mode))
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.model.page = Page::Field;
                        hub.model.field.focus(id);
                        hub.focus.focus(window, cx);
                        cx.notify();
                    })),
            );
            if selected {
                for (slot, label) in ["Primary", "Partner"].into_iter().enumerate() {
                    let name = sim.pads.label(&model.gamepads, slot);
                    destinations = destinations.child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .gap_2()
                            .child(div().text_color(p.muted).child(label))
                            .child(popup_button(
                                Button::new(("binding", slot))
                                    .child(div().max_w(ui_px(185.)).truncate().child(name))
                                    .child(icon("down", p.dim)),
                                Anchor::TopRight,
                                move |hub| {
                                    let model = &hub.model;
                                    let Some(tab) =
                                        model.field.tabs.iter().find(|tab| tab.id == id)
                                    else {
                                        return vec![];
                                    };
                                    let Source::Simulation(sim) = &tab.source else {
                                        return vec![];
                                    };
                                    sim.pads
                                        .choices(&model.gamepads, slot)
                                        .into_iter()
                                        .map(|(binding, name, selected)| {
                                            toggle(name, selected, move |hub, _, _| {
                                                if let Some(tab) = hub.model.field.tab_mut(id) {
                                                    if let Source::Simulation(sim) = &mut tab.source
                                                    {
                                                        sim.pads.select(slot, binding);
                                                    }
                                                }
                                            })
                                        })
                                        .collect()
                                },
                                p,
                                cx,
                            )),
                    );
                }
            }
        }
        panel = panel.child(destinations);
        let detached = model
            .field
            .tabs
            .iter()
            .any(|tab| tab.detached && target == Some(tab.id));
        let hint = if detached {
            "This simulation is in a separate window. Close Devices and keep the main Hub window focused to drive."
        } else if any {
            "Select a simulation or click its pane. HID input follows focus in Driver mode and pauses while Devices is open."
        } else {
            "Open a simulation to assign HID gamepads. A V5 Controller in serial mode is for uploads."
        };
        panel.child(div().text_size(ui_px(12.)).text_color(p.muted).child(hint))
    }
}
