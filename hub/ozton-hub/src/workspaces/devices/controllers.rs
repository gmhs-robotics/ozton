//! V5 Serial Controllers, HID Gamepads (gilrs), and simulator input routing.
use gpui::{prelude::*, *};
use gpui_component::button::Button as ComponentButton;
use ozton_v5::{ControllerLink, DeviceKind};

use super::{detail_row, status_pill};
use crate::{
    shell::{
        commands::{Command, DeviceCommand},
        context_menus::toggle_command,
        popup_menus::popup_button,
        Hub,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{self, icons::icon, Button, SectionBlock},
    workspaces::field::Source,
};

fn battery_color(pct: u8, p: Palette) -> Rgba {
    if pct >= 40 {
        p.green
    } else if pct >= 20 {
        p.yellow
    } else {
        p.red
    }
}

impl Hub {
    pub(super) fn devices_controllers_section(&self, p: Palette, cx: &Context<Self>) -> Div {
        let model = &self.model;
        let v5 = &model.v5;
        let snap = v5.snapshot.as_ref();
        let ctrl_devices: Vec<_> = v5
            .devices
            .iter()
            .filter(|d| d.kind == DeviceKind::Controller)
            .collect();
        let v5_ctrl_connected = !ctrl_devices.is_empty()
            || snap.is_some_and(|s| s.radio_connected || s.controller_battery_pct.is_some());
        let hid_count = model.gamepads.count();

        let mut rows: Vec<AnyElement> = Vec::new();

        // Top controller status + refresh row
        let link_label = if v5_ctrl_connected {
            match snap.map(|s| s.link) {
                Some(ControllerLink::Wireless) => "V5 Radio",
                Some(ControllerLink::DirectBrain) if snap.is_some_and(|s| s.radio_connected) => {
                    "V5 Radio"
                }
                Some(ControllerLink::Tethered) => "V5 Tethered",
                Some(ControllerLink::ControllerOnly) => "V5 Serial (unlinked)",
                _ => "V5 Serial",
            }
        } else {
            "No V5 Controller"
        };
        rows.push(
            div()
                .flex()
                .flex_wrap()
                .items_center()
                .justify_between()
                .gap_3()
                .px_4()
                .py_3()
                .child(
                    div()
                        .flex()
                        .flex_wrap()
                        .items_center()
                        .gap_2()
                        .child(icon(
                            "controller",
                            if hid_count > 0 || v5_ctrl_connected {
                                p.green
                            } else {
                                p.dim
                            },
                        ))
                        .child(status_pill(
                            link_label,
                            if v5_ctrl_connected { p.green } else { p.dim },
                            p,
                        ))
                        .child(status_pill(
                            model.gamepads.status(),
                            if hid_count > 0 { p.green } else { p.dim },
                            p,
                        )),
                )
                .child(
                    Button::Secondary
                        .component("devices-ctrl-refresh", true, p)
                        .child(icon("refresh", p.muted))
                        .child("Refresh")
                        .on_click(cx.listener(|hub, _, window, cx| {
                            hub.dispatch(
                                Command::Device(DeviceCommand::RefreshControllers),
                                window,
                                cx,
                            );
                        })),
                )
                .into_any_element(),
        );

        // V5 serial controller telemetry details
        if let Some(s) = snap {
            if let Some(pct) = s.controller_battery_pct {
                rows.push(
                    detail_row(
                        "V5 Controller battery",
                        format!("{pct}%"),
                        battery_color(pct, p),
                        p,
                    )
                    .into_any_element(),
                );
            }
            if s.has_partner_controller {
                let partner = s
                    .partner_battery_pct
                    .map_or_else(|| "Connected".to_owned(), |pct| format!("{pct}%"));
                rows.push(detail_row("Partner controller", partner, p.green, p).into_any_element());
            }
        }
        if !ctrl_devices.is_empty() {
            let ports_text = ctrl_devices
                .iter()
                .map(|d| d.label())
                .collect::<Vec<_>>()
                .join(", ");
            rows.push(detail_row("Controller USB port", ports_text, p.muted, p).into_any_element());
        }

        // Simulator target picker & HID gamepad slot bindings
        let sim_tabs: Vec<_> = model
            .field
            .tabs
            .iter()
            .filter_map(|tab| match &tab.source {
                Source::Simulation(sim) => Some((tab, sim)),
                _ => None,
            })
            .collect();

        let active_sim_id = model
            .field
            .active
            .filter(|id| sim_tabs.iter().any(|(tab, _)| tab.id == *id))
            .or_else(|| sim_tabs.first().map(|(tab, _)| tab.id));

        let mut target_panel = div().flex().flex_col().gap_2p5().px_4().py_3().child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .text_size(ui_px(12.5))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child("Simulator target & HID bindings"),
                )
                .when(model.project.is_some(), |el| {
                    el.child(
                        Button::Quiet
                            .component("devices-new-sim", true, p)
                            .child(icon("plus", p.accent))
                            .child("New simulation")
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.dispatch(
                                    Command::Device(DeviceCommand::AddSimulation),
                                    window,
                                    cx,
                                );
                            })),
                    )
                }),
        );

        if sim_tabs.is_empty() {
            target_panel = target_panel.child(
                div()
                    .text_size(ui_px(12.5))
                    .text_color(p.muted)
                    .child("Open a Simulation tab in Field to route HID gamepads (Primary and Partner). V5 Controllers in serial mode handle firmware uploads and wireless downloads."),
            );
        } else {
            let mut list = div().flex().flex_col().gap_1p5();
            for (tab, sim) in &sim_tabs {
                let id = tab.id;
                let selected = active_sim_id == Some(id);
                let mode = if sim.is_driver_active() {
                    "Driver active"
                } else if sim.running() {
                    "Running"
                } else {
                    "Stopped"
                };

                let mut row = div()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .p_2p5()
                    .rounded_lg()
                    .bg(p.bg)
                    .border_1()
                    .border_color(if selected { p.accent } else { p.border })
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .gap_2()
                            .child(
                                div()
                                    .id(("devices-sim-target", id))
                                    .flex_1()
                                    .min_w_0()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .rounded_md()
                                    .px_1()
                                    .py_0p5()
                                    .map(|el| ui::interactive(el, p))
                                    .role(Role::Button)
                                    .aria_selected(selected)
                                    .child(icon(
                                        if selected { "check" } else { "sim" },
                                        if selected { p.accent } else { p.dim },
                                    ))
                                    .child(
                                        div()
                                            .flex_1()
                                            .min_w_0()
                                            .truncate()
                                            .text_size(ui_px(13.))
                                            .font_weight(if selected {
                                                FontWeight::SEMIBOLD
                                            } else {
                                                FontWeight::MEDIUM
                                            })
                                            .text_color(p.text)
                                            .child(tab.title()),
                                    )
                                    .child(
                                        div()
                                            .font_family(mono_font())
                                            .text_size(ui_px(11.5))
                                            .text_color(p.muted)
                                            .child(mode),
                                    )
                                    .on_click(cx.listener(move |hub, _, window, cx| {
                                        hub.dispatch(
                                            Command::Device(DeviceCommand::SelectSimulation(id)),
                                            window,
                                            cx,
                                        );
                                    })),
                            )
                            .child(
                                Button::Quiet
                                    .component(("devices-sim-open", id), true, p)
                                    .child(icon("field", p.accent))
                                    .child("Open in Field")
                                    .on_click(cx.listener(move |hub, _, w, cx| {
                                        hub.focus.focus(w, cx);
                                        hub.dispatch(Command::FocusTab(id), w, cx);
                                    })),
                            ),
                    );

                if selected {
                    let mut bindings_row = div().flex().flex_wrap().gap_3().pl_5();
                    for (slot, label) in ["Primary", "Partner"].into_iter().enumerate() {
                        let name = sim.pads.label(&model.gamepads, slot);
                        bindings_row = bindings_row.child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .child(div().text_size(ui_px(12.)).text_color(p.dim).child(label))
                                .child(popup_button(
                                    ComponentButton::new(("devices-binding", id * 2 + slot as u64))
                                        .child(div().max_w(ui_px(200.)).truncate().child(name))
                                        .child(icon("down", p.dim)),
                                    Anchor::TopRight,
                                    move |hub| {
                                        let m = &hub.model;
                                        let Some(tab) = m.field.tabs.iter().find(|t| t.id == id)
                                        else {
                                            return vec![];
                                        };
                                        let Source::Simulation(sim) = &tab.source else {
                                            return vec![];
                                        };
                                        sim.pads
                                            .choices(&m.gamepads, slot)
                                            .into_iter()
                                            .map(|(binding, name, is_sel)| {
                                                toggle_command(
                                                    name,
                                                    is_sel,
                                                    Command::Device(
                                                        DeviceCommand::BindController {
                                                            tab: id,
                                                            slot,
                                                            binding,
                                                        },
                                                    ),
                                                )
                                            })
                                            .collect()
                                    },
                                    p,
                                    cx,
                                )),
                        );
                    }
                    row = row.child(bindings_row);
                }

                list = list.child(row);
            }
            target_panel = target_panel.child(list);
        }

        rows.push(target_panel.into_any_element());

        SectionBlock::new("Controllers & Input", p)
            .description("V5 Serial Controllers, desktop HID gamepads (gilrs), and active simulation input routing.")
            .rows(rows)
            .into_div()
    }
}
