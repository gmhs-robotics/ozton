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

mod navigation {
    use super::*;
    use crate::{app::controller::PadButton::*, workspaces::settings::SettingsSection};

    impl Hub {
        pub(super) fn input_navigation(&self, p: Palette, cx: &Context<Self>) -> Div {
            let g = self.controller_prompts(p);
            let selector = popup_button(
                Trigger::new("ui-controller")
                    .accessibility_label("Controller for Hub navigation")
                    .child(
                        div()
                            .truncate()
                            .max_w(ui_px(270.))
                            .child(self.navigation_device_label()),
                    )
                    .child(icon("down", p.dim)),
                Anchor::TopLeft,
                |hub| {
                    hub.model
                        .gamepads
                        .navigation_choices()
                        .into_iter()
                        .map(|(id, name, active)| {
                            toggle_command(name, active, Command::Device(Device::NavigateWith(id)))
                        })
                        .collect()
                },
                p,
                cx,
            );
            let row = div()
                .flex()
                .items_center()
                .flex_wrap()
                .gap_2()
                .py_2()
                .child(selector)
                .child(div().flex_1())
                .children(
                    [
                        ("Controller", SettingsSection::Controller),
                        ("Keyboard", SettingsSection::Keybindings),
                        ("Mouse & 3D", SettingsSection::Viewport),
                    ]
                    .map(|(label, section)| {
                        Button::Secondary
                            .component(("input-settings", section as usize), true, p)
                            .child(label)
                            .on_click(cx.listener(move |hub, _, w, cx| {
                                hub.dispatch(Command::OpenSettings(section), w, cx);
                            }))
                    }),
                );
            let shortcut = self
                .model
                .prefs
                .keybindings
                .display_for(crate::app::keybindings::ShortcutAction::QuickActions);
            let guide = div().flex().flex_col().gap_2().py_2()
                .text_size(ui_px(13.)).text_color(p.muted)
                .child(div().flex().items_center().flex_wrap().gap_3()
                    .child(g.hint(g.stick(false), "Move"))
                    .child(g.hint(g.glyph(South), "Select"))
                    .child(g.hint(g.glyph(East), "Back"))
                    .child(g.hint(g.glyph(North), "Quick actions"))
                    .child(g.hint(g.glyph(West), "Keyboard"))
                    .child(g.hint(g.menu(), "Drive / navigate")))
                .child("Use the D-pad or left stick to move. Bumpers switch tabs or action groups. Triggers move between controls.")
                .child(div().flex().flex_wrap().items_center().gap_2()
                    .child(format!("Active input · {}", self.active_input_label()))
                    .child("Tab to move, Enter to select, Esc to go back")
                    .when(!shortcut.is_empty(), |el| el.child(
                        div().flex().items_center().gap_1()
                            .child(crate::ui::KbdGroup::from_shortcut(&shortcut, p).compact())
                            .child("Quick actions")
                    )));
            SectionBlock::new("Hub navigation", p)
                .description("Automatic follows the current simulation’s primary or partner gamepad, then the first available gamepad.")
                .rows(vec![row.into_any_element(), guide.into_any_element()]).into_div()
        }
    }
}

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
            .find(|(t, _)| Some(t.id) == field.input_target())
            .or_else(|| tabs.next());
        let mut panel = div().flex().flex_col().py_2().gap_3();
        let mut row = div().flex().flex_wrap().gap_2().items_center();
        if let Some((tab, sim)) = target {
            let id = tab.id;
            let detached = tab.detached;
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
                        .child(if detached {
                            "Move to Main Window"
                        } else {
                            "Open in Field"
                        })
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            hub.focus.focus(w, cx);
                            hub.dispatch(
                                if detached {
                                    Command::DetachFieldTab(id, false)
                                } else {
                                    Command::FocusTab(id)
                                },
                                w,
                                cx,
                            );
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
            "Automatic assigns available gamepads. On-screen controls also feed Primary unless assigned elsewhere. Return to Field to drive."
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
            .description(format!("On-screen controls · {}", model.gamepads.status()))
            .rows(vec![
                div().py_2().child(row).into_any_element(),
                panel.child(note(hint)).into_any_element(),
            ])
            .into_div();
        div()
            .flex()
            .flex_col()
            .gap_4()
            .child(self.input_navigation(p, cx))
            .child(routing)
    }
}
