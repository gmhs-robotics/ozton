//! VEXcode-inspired top-bar Brain and Controller status pills with an expandable popover.
use ozton_v5::{ControllerLink, DeviceKind};

use super::*;
use crate::theme::ui_px;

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
    pub(super) fn device_bar(&self, p: Palette, compact: bool, cx: &Context<Self>) -> Div {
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

        let brain_dot = if v5.paused_for_io {
            p.yellow
        } else if brain_connected {
            p.green
        } else {
            p.dimmer
        };
        let brain_icon_color = if brain_connected || v5.paused_for_io {
            p.text
        } else {
            p.dim
        };

        let brain_label = if v5.paused_for_io {
            "Live USB".to_owned()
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
                (Some(pct), Some(slot)) => format!("{base} · {pct}% · S{slot}"),
                (Some(pct), None) => format!("{base} · {pct}%"),
                (None, Some(slot)) => format!("{base} · S{slot}"),
                (None, None) => base,
            }
        } else {
            "No Brain".to_owned()
        };

        let brain_tip = if v5.paused_for_io {
            "Hardware polling paused while Live USB capture or upload is active".to_owned()
        } else if let Some(s) = snap {
            format!(
                "{}{} · click for connected devices",
                s.product,
                s.brain_battery_pct
                    .map_or_else(String::new, |pct| format!(" · {pct}%"))
            )
        } else {
            "No V5 Brain connected · click to inspect ports".to_owned()
        };

        let ctrl_dot = if v5.paused_for_io && ctrl_dev.is_some() {
            p.yellow
        } else if let Some(s) = snap {
            match s.link {
                ControllerLink::ControllerOnly => p.yellow,
                ControllerLink::Tethered | ControllerLink::Wireless => p.green,
                ControllerLink::DirectBrain if s.radio_connected => p.green,
                ControllerLink::DirectBrain => p.dimmer,
            }
        } else if ctrl_connected {
            p.yellow
        } else {
            p.dimmer
        };
        let ctrl_icon_color = if ctrl_connected { p.text } else { p.dim };

        let ctrl_label = if let Some(s) = snap {
            let link_tag = match s.link {
                ControllerLink::Tethered => "USB",
                ControllerLink::Wireless => "Radio",
                ControllerLink::ControllerOnly => "No link",
                ControllerLink::DirectBrain if s.radio_connected => "Radio",
                ControllerLink::DirectBrain => "None",
            };
            let prefix = if ctrl_count > 1 {
                format!("{ctrl_count} Ctrls")
            } else if ctrl_connected {
                let mut text = match s.controller_battery_pct {
                    Some(pct) => format!("{link_tag} · {pct}%"),
                    None => link_tag.to_owned(),
                };
                if s.has_partner_controller {
                    text.push_str(" +P");
                }
                text
            } else {
                "No Ctrl".to_owned()
            };
            prefix
        } else if ctrl_dev.is_some() {
            "Ctrl USB".to_owned()
        } else {
            "No Ctrl".to_owned()
        };

        let ctrl_tip = if let Some(s) = snap {
            format!(
                "Controller: {}{} · click for details",
                match s.link {
                    ControllerLink::Tethered => "tethered to Brain",
                    ControllerLink::Wireless => "wireless link to Brain",
                    ControllerLink::ControllerOnly => "connected via USB (no Brain linked)",
                    ControllerLink::DirectBrain if s.radio_connected => "linked over VEXnet",
                    ControllerLink::DirectBrain => "not detected",
                },
                s.radio_quality
                    .map_or_else(String::new, |q| format!(" · signal {q}%"))
            )
        } else {
            "No V5 Controller connected · click to inspect ports".to_owned()
        };

        let active = v5.popover_open;
        let pill = |id: &'static str,
                    glyph: &'static str,
                    dot: Rgba,
                    fg: Rgba,
                    label: String,
                    tip: String| {
            div()
                .id(id)
                .flex()
                .flex_none()
                .items_center()
                .gap_1p5()
                .h(ui_px(28.))
                .px(if compact { px(8.) } else { px(9.) })
                .rounded_md()
                .cursor_pointer()
                .hover(move |s| s.bg(p.raised))
                .tooltip(move |w, cx| {
                    gpui_component::tooltip::Tooltip::new(tip.clone()).build(w, cx)
                })
                .child(div().size(ui_px(7.)).rounded_full().bg(dot).flex_none())
                .child(icon(glyph, fg))
                .when(!compact, |el| {
                    el.child(
                        div()
                            .text_size(ui_px(12.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(fg)
                            .max_w(ui_px(148.))
                            .truncate()
                            .child(label),
                    )
                })
                .on_click(cx.listener(|hub, _, _, cx| {
                    hub.model.v5.popover_open = !hub.model.v5.popover_open;
                    hub.menu = None;
                    cx.notify();
                }))
        };

        div()
            .flex()
            .flex_none()
            .items_center()
            .gap_0p5()
            .p_0p5()
            .rounded_md()
            .bg(if active { p.raised } else { p.bg })
            .border_1()
            .border_color(if active { p.accent } else { p.border })
            .child(pill(
                "top-brain-pill",
                "brain",
                brain_dot,
                brain_icon_color,
                brain_label,
                brain_tip,
            ))
            .child(div().w_px().h(ui_px(16.)).bg(p.border))
            .child(pill(
                "top-ctrl-pill",
                "controller",
                ctrl_dot,
                ctrl_icon_color,
                ctrl_label,
                ctrl_tip,
            ))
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
            .id("device-popover")
            .w(ui_px(340.))
            .max_w(relative(0.92))
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .rounded_xl()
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
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(icon("brain", p.accent))
                        .child(
                            div()
                                .text_size(ui_px(14.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("V5 Devices"),
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(
                            div()
                                .id("popover-refresh-v5")
                                .flex()
                                .items_center()
                                .gap_1()
                                .px_2()
                                .py_1()
                                .rounded_md()
                                .cursor_pointer()
                                .text_size(ui_px(12.))
                                .text_color(p.muted)
                                .hover(move |s| s.bg(p.raised).text_color(p.text))
                                .child(icon("refresh", p.muted))
                                .child("Refresh")
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.v5.trigger_refresh();
                                    cx.notify();
                                })),
                        )
                        .child(
                            div()
                                .id("popover-close-v5")
                                .size(ui_px(26.))
                                .flex()
                                .items_center()
                                .justify_center()
                                .rounded_md()
                                .cursor_pointer()
                                .hover(move |s| s.bg(p.raised))
                                .child(icon("close", p.dim))
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.v5.popover_open = false;
                                    cx.notify();
                                })),
                        ),
                ),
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
                    .map_or_else(String::new, |q| format!(" · {q}%"));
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
                    || format!("Slot {slot_num} · Empty"),
                    |n| format!("Slot {slot_num} · {n}"),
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
                            .child("BRAIN SLOTS (CLICK TO TARGET)"),
                    )
                    .child(strip),
            );
        } else if v5.devices.is_empty() {
            card = card.child(
                div()
                    .p_3()
                    .rounded_lg()
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.border)
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child("Plug in a V5 Brain or Controller over USB to inspect slots, battery, and smart ports automatically."),
            );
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
            div()
                .id("popover-open-firmware")
                .flex()
                .items_center()
                .justify_center()
                .gap_2()
                .h(ui_px(32.))
                .rounded_md()
                .bg(p.raised)
                .border_1()
                .border_color(p.border)
                .cursor_pointer()
                .text_size(ui_px(12.))
                .font_weight(FontWeight::MEDIUM)
                .text_color(p.text)
                .hover(move |s| s.border_color(p.outline))
                .child(icon("chip", p.accent))
                .child("Open Firmware & slots")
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
                    .pt(px(52.))
                    .pr(ui_px(16.))
                    .child(card),
            )
    }
}
