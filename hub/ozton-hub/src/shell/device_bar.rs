//! V5 status and connection details.
mod inputs;
use gpui_component::{button::ButtonGroup, Selectable as _};
use ozton_v5::{ControllerLink, DeviceKind};

use super::*;
use crate::{
    theme::ui_px,
    ui::{icons::icon_sized, Button, ButtonSize},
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

fn channel_label(ch: u8) -> String {
    match ch {
        5 => "Download (5)".to_owned(),
        9 => "Re-pairing (9)".to_owned(),
        245 => "Bluetooth (245)".to_owned(),
        other => format!("Pit ({other})"),
    }
}

impl Hub {
    pub(super) fn device_bar(&self, p: Palette, compact: bool, cx: &Context<Self>) -> ButtonGroup {
        let (phone_listening, phone_recent_poll) = self.model.field.companion_sync_status();
        let phone_publishers = self.model.field.companion_publisher_count();
        let phone_active = phone_publishers > 0 || phone_recent_poll;
        let phone_icon_color = if phone_active {
            p.green
        } else if phone_listening {
            p.yellow
        } else {
            p.dimmer
        };
        let phone_label = if phone_publishers > 1 {
            format!("{phone_publishers} iPhones")
        } else if phone_active {
            "iPhone".to_owned()
        } else if phone_listening {
            "Pairing…".to_owned()
        } else {
            "No iPhone".to_owned()
        };
        let phone_tip = if let Some(url) = self.model.field.companion_url() {
            if phone_publishers > 0 {
                format!("iPhone companion · {phone_publishers} active stream(s) on {url}")
            } else if phone_recent_poll {
                format!("iPhone companion connected on {url}")
            } else {
                format!("iPhone companion listening on {url} · waiting for connection")
            }
        } else {
            "iPhone companion pairing and camera streams".to_owned()
        };
        let phone_open = self.menu == Some(Menu::Phone);

        let v5 = &self.model.v5;
        let snap = v5.snapshot.as_ref();
        let brain_dev = v5.brain_device();
        let ctrl_dev = v5.controller_device();
        let brain_count = v5.brains_count();
        let ctrl_count = v5.controllers_count();

        let brain_via_ctrl = snap
            .is_some_and(|s| matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless));
        let brain_connected = brain_dev.is_some() || brain_via_ctrl;
        let ctrl_connected = ctrl_dev.is_some()
            || snap.is_some_and(|s| s.radio_connected || s.controller_battery_pct.is_some());

        let brain_icon_color = if v5.paused_for_io {
            p.yellow
        } else if brain_connected {
            p.green
        } else {
            p.dimmer
        };
        let brain_label = if v5.paused_for_io {
            "Serial busy".to_owned()
        } else if brain_connected {
            let base = snap
                .and_then(|s| s.brain_name.as_deref())
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .unwrap_or_else(|| {
                    if brain_count > 1 {
                        format!("{brain_count} Brains")
                    } else {
                        "Brain".to_owned()
                    }
                });
            match (
                snap.and_then(|s| s.brain_battery_pct),
                snap.and_then(|s| s.running_slot),
            ) {
                (Some(pct), Some(slot)) => format!("{base}  {pct}%  S{slot}"),
                (Some(pct), None) => format!("{base}  {pct}%"),
                (None, Some(slot)) => format!("{base}  S{slot}"),
                (None, None) => base,
            }
        } else {
            "No Brain".to_owned()
        };

        let hid = self.model.gamepads.count();
        let ctrl_icon_color = if v5.paused_for_io && ctrl_dev.is_some() {
            p.yellow
        } else if hid > 0
            || snap.is_some_and(|s| {
                s.radio_connected
                    || matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless)
            })
        {
            p.green
        } else if ctrl_connected {
            p.yellow
        } else {
            p.dimmer
        };
        let ctrl_label = if hid > 0 {
            if hid == 1 {
                "HID gamepad".into()
            } else {
                format!("{hid} HID gamepads")
            }
        } else if ctrl_count > 1 {
            format!("{ctrl_count} controllers")
        } else if ctrl_connected {
            let link = match snap.map(|s| s.link) {
                Some(ControllerLink::Wireless) => "Radio",
                Some(ControllerLink::DirectBrain) if snap.is_some_and(|s| s.radio_connected) => {
                    "Radio"
                }
                Some(ControllerLink::Tethered) => "Tethered",
                Some(ControllerLink::ControllerOnly) => "Serial (unlinked)",
                _ => "Serial",
            };
            let mut text = snap
                .and_then(|s| s.controller_battery_pct)
                .map_or_else(|| link.to_owned(), |pct| format!("{link}  {pct}%"));
            if snap.is_some_and(|s| s.has_partner_controller) {
                text.push_str(" +P");
            }
            text
        } else {
            "No controller".to_owned()
        };

        let popover_open = v5.popover_open;
        let icon_px = ButtonSize::Sm.icon_px();
        let item = |id: &'static str,
                    glyph: &'static str,
                    fg: Rgba,
                    connected: bool,
                    selected: bool,
                    label: String,
                    aria: &'static str,
                    tip: String| {
            Button::Quiet
                .component_sized(id, ButtonSize::Sm, true, p)
                .accessibility_label(aria)
                .selected(selected)
                .aria_selected(selected)
                .when(selected, |el| el.bg(p.raised).text_color(p.text))
                .when(compact, |el| el.w(ui_px(30.)).px_0())
                .tooltip(tip)
                .child(icon_sized(glyph, fg, icon_px))
                .when(!compact, |el| {
                    el.child(
                        div()
                            .text_size(ui_px(12.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(if selected {
                                p.text
                            } else if connected {
                                p.muted
                            } else {
                                p.dim
                            })
                            .max_w(ui_px(128.))
                            .truncate()
                            .child(label),
                    )
                })
        };

        let phone_btn = item(
            "top-phone",
            "phone",
            phone_icon_color,
            phone_active || phone_listening,
            phone_open,
            phone_label,
            "iPhone companion pairing and camera streams",
            phone_tip,
        )
        .on_click(cx.listener(|hub, _, window, cx| {
            hub.focus.focus(window, cx);
            hub.model.v5.popover_open = false;
            hub.menu = if hub.menu == Some(Menu::Phone) {
                None
            } else {
                Some(Menu::Phone)
            };
            cx.notify();
        }));

        let brain_btn = item(
            "top-brain",
            "brain",
            brain_icon_color,
            brain_connected || v5.paused_for_io,
            popover_open,
            brain_label,
            "V5 serial connections and refresh",
            "V5 serial connections and refresh".to_owned(),
        )
        .on_click(cx.listener(|hub, _, window, cx| {
            hub.focus.focus(window, cx);
            hub.model.v5.popover_open = !hub.model.v5.popover_open;
            hub.menu = None;
            cx.notify();
        }));

        let ctrl_btn = item(
            "top-controller",
            "controller",
            ctrl_icon_color,
            hid > 0 || ctrl_connected,
            popover_open,
            ctrl_label,
            "Controller connections and simulator input",
            "Controller connections and simulator input".to_owned(),
        )
        .on_click(cx.listener(|hub, _, window, cx| {
            hub.focus.focus(window, cx);
            hub.model.v5.popover_open = !hub.model.v5.popover_open;
            hub.menu = None;
            cx.notify();
        }));

        ButtonGroup::new("device-group")
            .bg(p.panel)
            .rounded_md()
            .border_1()
            .border_color(if popover_open || phone_open {
                p.outline
            } else {
                p.border
            })
            .child(phone_btn)
            .child(brain_btn)
            .child(ctrl_btn)
    }

    pub(super) fn device_popover(&self, p: Palette, cx: &Context<Self>) -> Div {
        let v5 = &self.model.v5;
        let snap = v5.snapshot.as_ref();
        let target_slot = self.model.deployment.target_slot();

        let status_row = |label: &'static str, value: String, color: Rgba| {
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_3()
                .text_size(ui_px(12.))
                .child(div().text_color(p.dim).child(label))
                .child(
                    div()
                        .font_family(crate::theme::mono_font())
                        .text_color(color)
                        .truncate()
                        .child(value),
                )
        };

        let mut card = div()
            .flex_none()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .rounded_lg()
            .p_4()
            .flex()
            .flex_col()
            .gap_3()
            .shadow_lg()
            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation());

        // Header
        card = card.child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .pb_2()
                .border_b_1()
                .border_color(p.border)
                .child(
                    div().flex().items_center().gap_2().child(
                        div()
                            .text_size(ui_px(14.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Devices"),
                    ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(
                            Button::Quiet
                                .component("popover-refresh-v5", true, p)
                                .child(icon("refresh", p.muted))
                                .child(if v5.refreshing() {
                                    "Refreshing…"
                                } else {
                                    "Refresh devices"
                                })
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    for tab in &mut hub.model.field.tabs {
                                        if let Source::Usb(live) = &mut tab.source {
                                            live.invalidate_devices();
                                        }
                                    }
                                    hub.model.gamepads.refresh();
                                    hub.model.v5.trigger_refresh();
                                    cx.notify();
                                })),
                        )
                        .child(
                            Button::Quiet
                                .component("popover-close-v5", true, p)
                                .size(ui_px(32.))
                                .px_0()
                                .child(icon("close", p.dim))
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.v5.popover_open = false;
                                    cx.notify();
                                })),
                        ),
                ),
        );

        card = card.child(self.simulator_inputs(p, cx)).child(
            div()
                .border_t_1()
                .border_color(p.border)
                .pt_3()
                .text_size(ui_px(13.))
                .font_weight(FontWeight::SEMIBOLD)
                .child("V5 serial"),
        );
        if v5.paused_for_io {
            card = card.child(
                div()
                    .p_2p5()
                    .rounded_md()
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.yellow)
                    .text_size(ui_px(12.))
                    .text_color(p.yellow)
                    .child("Polling paused while Live USB capture, upload, or terminal job owns the serial port."),
            );
        }

        // Brain & Controller detail rows
        if let Some(s) = snap {
            let mut details = div()
                .flex()
                .flex_col()
                .gap_1p5()
                .p_2p5()
                .rounded_lg()
                .bg(p.bg)
                .border_1()
                .border_color(p.border);

            let title = s
                .brain_name
                .as_deref()
                .filter(|n| !n.is_empty())
                .map_or_else(|| s.product.clone(), |n| format!("{n} ({})", s.product));
            details = details.child(status_row("Hardware", title, p.text));
            if let Some(team) = &s.team_number {
                details = details.child(status_row("Team", team.clone(), p.text));
            }
            if let Some(ver) = &s.vexos_version {
                details = details.child(status_row("VEXos", ver.clone(), p.text));
            }
            if let Some(pct) = s.brain_battery_pct {
                let text = if s.brain_charging {
                    format!("{pct}% (charging)")
                } else {
                    format!("{pct}%")
                };
                details = details.child(status_row("Brain battery", text, battery_color(pct, p)));
            }
            if let Some(pct) = s.controller_battery_pct {
                details = details.child(status_row(
                    "Controller battery",
                    format!("{pct}%"),
                    battery_color(pct, p),
                ));
            }
            if s.has_partner_controller {
                let partner = s
                    .partner_battery_pct
                    .map_or_else(|| "Connected".to_owned(), |pct| format!("{pct}%"));
                details = details.child(status_row("Partner controller", partner, p.text));
            }
            if let Some(ch) = s.radio_channel {
                let sig = s
                    .radio_quality
                    .map_or_else(String::new, |q| format!("  {q}%"));
                details = details.child(status_row(
                    "Radio",
                    format!("{}{sig}", channel_label(ch)),
                    if s.radio_connected { p.green } else { p.dim },
                ));
            }
            if let Some(slot) = s.running_slot {
                details = details.child(status_row("Running", format!("Slot {slot}"), p.green));
            } else if let Some(sys) = &s.running_system_program {
                details = details.child(status_row("Running", sys.clone(), p.green));
            }
            if !s.smart_devices.is_empty() {
                details = details.child(status_row(
                    "Smart devices",
                    format!("{} detected", s.smart_devices.len()),
                    p.text,
                ));
            }
            if let Some(count) = s.event_log_count {
                details = details.child(status_row("Event log", format!("{count} entries"), p.dim));
            }
            card = card.child(details);

            // Mini 8-slot strip
            let mut strip = div().flex().gap_1().w_full();
            for slot in &s.slots {
                let is_target = slot.slot == target_slot;
                let is_running = s.running_slot == Some(slot.slot);
                let bg = if is_running {
                    p.green
                } else if slot.occupied {
                    p.raised
                } else {
                    p.bg
                };
                let fg = if is_running {
                    p.on_action
                } else if slot.occupied {
                    p.text
                } else {
                    p.dim
                };
                let slot_num = slot.slot;
                let tip = slot.name.as_deref().map_or_else(
                    || format!("Slot {slot_num}  Empty"),
                    |n| format!("Slot {slot_num}  {n}"),
                );
                strip = strip.child(
                    div()
                        .id(("pop-slot", usize::from(slot_num)))
                        .flex_1()
                        .h(ui_px(28.))
                        .rounded_md()
                        .bg(bg)
                        .border(px(if is_target { 2. } else { 1. }))
                        .border_color(if is_target { p.accent } else { p.border })
                        .flex()
                        .items_center()
                        .justify_center()
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(12.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(fg)
                        .cursor_pointer()
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(tip.clone()).build(w, cx)
                        })
                        .child(slot_num.to_string())
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.deployment.set_slot(slot_num);
                            hub.model.v5.popover_open = false;
                            hub.model.page = Page::Deploy;
                            cx.notify();
                        })),
                );
            }
            card = card.child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1p5()
                    .child(
                        div()
                            .text_size(ui_px(11.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child("Choose upload slot"),
                    )
                    .child(strip),
            );
        } else if v5.devices.is_empty() {
            card =
                card.child(div().text_size(ui_px(13.)).text_color(p.muted).child(
                    "Connect a Brain or V5 Controller over USB for uploads and diagnostics.",
                ));
        }

        // Raw USB port list
        if !v5.devices.is_empty() {
            let mut ports = div().flex().flex_col().gap_1();
            for dev in &v5.devices {
                let kind_glyph = match dev.kind {
                    DeviceKind::Brain => "brain",
                    DeviceKind::Controller => "controller",
                    DeviceKind::Unknown => "usb",
                };
                ports = ports.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .px_2()
                        .py_1()
                        .rounded_md()
                        .bg(p.bg)
                        .text_size(ui_px(11.))
                        .child(icon(kind_glyph, p.muted))
                        .child(
                            div()
                                .flex_1()
                                .font_family(crate::theme::mono_font())
                                .text_color(p.muted)
                                .truncate()
                                .child(dev.label()),
                        ),
                );
            }
            card = card.child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1()
                    .child(
                        div()
                            .text_size(ui_px(11.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child("USB PORTS"),
                    )
                    .child(ports),
            );
        }

        if let Some(err) = &v5.last_error {
            card = card.child(
                div()
                    .text_size(ui_px(11.))
                    .text_color(p.yellow)
                    .child(err.clone()),
            );
        }

        // Footer button to open Firmware page
        card = card.child(
            Button::Secondary
                .component("popover-open-firmware", true, p)
                .child(icon("chip", p.accent))
                .child("Firmware and slots")
                .on_click(cx.listener(|hub, _, _, cx| {
                    hub.model.v5.popover_open = false;
                    hub.model.page = Page::Deploy;
                    cx.notify();
                })),
        );

        div()
            .absolute()
            .inset_0()
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|hub, _, _, cx| {
                    hub.model.v5.popover_open = false;
                    cx.notify();
                }),
            )
            .child(
                div()
                    .flex()
                    .justify_end()
                    .h_full()
                    .pt(ui_px(52.))
                    .pb_3()
                    .pr(ui_px(16.))
                    .items_start()
                    .child(
                        div()
                            .id("device-popover")
                            .w(ui_px(390.))
                            .max_w(relative(0.96))
                            .max_h_full()
                            .overflow_y_scroll()
                            .child(card),
                    ),
            )
    }
}
