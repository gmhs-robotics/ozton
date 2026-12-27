//! A simulation is the destination. Each slot chooses its input independently.
use gpui::{prelude::*, *};
use gpui_component::button::Button as Trigger;

use crate::{
    shell::{
        commands::{Command, DeviceCommand as Device},
        context_menus::toggle_command,
        popup_menus::popup_button,
        Hub,
    },
    theme::{ui_px, Palette},
    ui::{icons::icon, Button, SectionBlock},
    workspaces::field::Source,
};

impl Hub {
    pub(super) fn devices_controllers_section(&self, p: Palette, cx: &Context<Self>) -> Div {
        let model = &self.model;
        let field = &model.field;
        let mut tabs = field.tabs.iter().filter_map(|tab| match &tab.source {
            Source::Simulation(sim) => Some((tab, sim)),
            _ => None,
        });
        let target = tabs
            .clone()
            .find(|(t, _)| Some(t.id) == field.active)
            .or_else(|| tabs.next());
        let mut panel = div().flex().flex_col().px_4().py_3().gap_3();
        let mut row = div().flex().flex_wrap().gap_2().items_center();
        if let Some((tab, sim)) = target {
            let id = tab.id;
            row = row
                .child(popup_button(
                    Trigger::new("drive-target")
                        .child(div().max_w(ui_px(215.)).truncate().child(tab.title()))
                        .child(icon("down", p.dim)),
                    Anchor::TopLeft,
                    move |hub| {
                        hub.model
                            .field
                            .tabs
                            .iter()
                            .filter(|tab| matches!(tab.source, Source::Simulation(_)))
                            .map(|tab| {
                                toggle_command(
                                    tab.title(),
                                    tab.id == id,
                                    Command::Device(Device::SelectSimulation(tab.id)),
                                )
                            })
                            .collect()
                    },
                    p,
                    cx,
                ))
                .child(
                    Button::Secondary
                        .component("drive-open", true, p)
                        .child("Open in Field")
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            hub.focus.focus(w, cx);
                            hub.dispatch(Command::FocusTab(id), w, cx);
                        })),
                );
            for (slot, label) in ["Primary", "Partner"].into_iter().enumerate() {
                let name = sim.pads.label(&model.gamepads, slot);
                panel = panel.child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .flex_wrap()
                        .gap_2()
                        .child(label)
                        .child(popup_button(
                            Trigger::new(("drive-slot", slot))
                                .child(div().max_w(ui_px(245.)).truncate().child(name))
                                .child(icon("down", p.dim)),
                            Anchor::TopRight,
                            move |hub| {
                                let m = &hub.model;
                                let Some(tab) = m.field.tabs.iter().find(|t| t.id == id) else {
                                    return vec![];
                                };
                                let Source::Simulation(sim) = &tab.source else {
                                    return vec![];
                                };
                                sim.pads
                                    .choices(&m.gamepads, slot)
                                    .into_iter()
                                    .map(|(binding, name, on)| {
                                        toggle_command(
                                            name,
                                            on,
                                            Command::Device(Device::BindController {
                                                tab: id,
                                                slot,
                                                binding,
                                            }),
                                        )
                                    })
                                    .collect()
                            },
                            p,
                            cx,
                        )),
                );
            }
        }
        row = row.child(div().flex_1()).child(
            Button::Secondary
                .component("drive-new", model.project.is_some(), p)
                .child(icon("plus", p.text))
                .child("New simulation")
                .on_click(cx.listener(|hub, _, w, cx| {
                    hub.focus.focus(w, cx);
                    hub.dispatch(Command::Device(Device::AddSimulation), w, cx);
                })),
        );
        let hint = if target.is_some() {
            "Automatic assigns available gamepads. Keyboard and on-screen controls also feed Primary unless assigned elsewhere. Return to Field to drive."
        } else if model.project.is_some() {
            "Create a simulation to assign the primary and partner controls."
        } else {
            "Open a robot project to create a simulation."
        };
        let note = |message: &str| {
            div()
                .text_size(ui_px(14.))
                .text_color(p.muted)
                .child(message.to_owned())
        };
        let routing = SectionBlock::new("Driving inputs", p)
            .description(format!(
                "Keyboard · On-screen controls · {}",
                model.gamepads.status()
            ))
            .rows(vec![
                div().px_4().py_2().child(row).into_any_element(),
                panel.child(note(hint)).into_any_element(),
            ])
            .into_div();
        let controls=SectionBlock::new("Controller navigation",p)
            .description("Use Steam Input’s Gamepad layout or connect a V5 Game Pad over USB.")
            .rows(vec![div().flex().flex_col().gap_2().px_4().py_3()
                .child(note("Left stick moves the pointer. A clicks or drags. Right stick scrolls. B goes back."))
                .child(note("X opens the keyboard. Y toggles fullscreen in a simulation. Menu switches between driving and navigation."))
                .child(note("With a keyboard, use WASD and the arrow keys for the two sticks."))
                .into_any_element()]).into_div();
        div()
            .flex()
            .flex_col()
            .gap_4()
            .child(routing)
            .child(controls)
    }
}
