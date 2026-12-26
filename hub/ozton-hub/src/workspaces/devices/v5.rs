//! V5 Brain hardware inspection, USB serial ports, and 8-slot program strip.
use gpui::{prelude::*, *};
use ozton_v5::{ControllerLink, DeviceKind};

use super::{detail_row, status_pill};
use crate::{
    shell::{Hub, Page},
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, Button, SectionBlock},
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

fn channel_label(ch: u8) -> String {
    match ch {
        5 => "Download (5)".to_owned(),
        9 => "Re-pairing (9)".to_owned(),
        245 => "Bluetooth (245)".to_owned(),
        other => format!("Pit ({other})"),
    }
}

impl Hub {
    pub(super) fn devices_v5_section(&self, p: Palette, cx: &Context<Self>) -> Div {
        let v5 = &self.model.v5;
        let snap = v5.snapshot.as_ref();
        let target_slot = self.model.deployment.target_slot();
        let brain_via_ctrl = snap
            .is_some_and(|s| matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless));
        let brain_connected = v5.brain_device().is_some() || brain_via_ctrl;
        let refreshing = v5.refreshing();

        let (status_label, status_color) = if v5.paused_for_io {
            ("Serial busy", p.yellow)
        } else if brain_connected {
            ("Connected", p.green)
        } else {
            ("Disconnected", p.dim)
        };

        let mut rows: Vec<AnyElement> = Vec::new();

        // Top connection bar row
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
                        .items_center()
                        .gap_2p5()
                        .child(icon("brain", status_color))
                        .child(status_pill(status_label, status_color, p))
                        .when_some(
                            snap.and_then(|s| s.brain_name.as_deref())
                                .filter(|n| !n.is_empty()),
                            |el, name| {
                                el.child(
                                    div()
                                        .text_size(ui_px(13.))
                                        .font_weight(FontWeight::SEMIBOLD)
                                        .text_color(p.text)
                                        .child(name.to_owned()),
                                )
                            },
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(
                            Button::Quiet
                                .component_sized(
                                    "devices-v5-refresh",
                                    crate::ui::ButtonSize::Sm,
                                    !refreshing,
                                    p,
                                )
                                .child(icon("refresh", p.muted))
                                .child(if refreshing {
                                    "Refreshing…"
                                } else {
                                    "Refresh"
                                })
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    for tab in &mut hub.model.field.tabs {
                                        if let Source::Usb(live) = &mut tab.source {
                                            live.invalidate_devices();
                                        }
                                    }
                                    hub.model.v5.trigger_refresh();
                                    cx.notify();
                                })),
                        )
                        .child(
                            Button::Quiet
                                .component_sized(
                                    "devices-v5-firmware",
                                    crate::ui::ButtonSize::Sm,
                                    true,
                                    p,
                                )
                                .child(icon("chip", p.accent))
                                .child("Open Firmware")
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.page = Page::Deploy;
                                    cx.notify();
                                })),
                        ),
                )
                .into_any_element(),
        );

        if v5.paused_for_io {
            rows.push(
                div()
                    .px_4()
                    .py_2p5()
                    .bg(p.bg)
                    .text_size(ui_px(12.))
                    .text_color(p.yellow)
                    .child("Serial polling is paused while Live USB capture, upload, or a terminal job owns the V5 port.")
                    .into_any_element(),
            );
        }

        if let Some(s) = snap {
            let hw = s
                .brain_name
                .as_deref()
                .filter(|n| !n.is_empty())
                .map_or_else(|| s.product.clone(), |n| format!("{n} ({})", s.product));
            rows.push(detail_row("Hardware", hw, p.text, p).into_any_element());
            if let Some(team) = &s.team_number {
                rows.push(detail_row("Team", team.clone(), p.text, p).into_any_element());
            }
            if let Some(ver) = &s.vexos_version {
                rows.push(detail_row("VEXos", ver.clone(), p.text, p).into_any_element());
            }
            if let Some(pct) = s.brain_battery_pct {
                let text = if s.brain_charging {
                    format!("{pct}% (charging)")
                } else {
                    format!("{pct}%")
                };
                rows.push(
                    detail_row("Brain battery", text, battery_color(pct, p), p).into_any_element(),
                );
            }
            if let Some(ch) = s.radio_channel {
                let sig = s
                    .radio_quality
                    .map_or_else(String::new, |q| format!(" · {q}%"));
                rows.push(
                    detail_row(
                        "Radio",
                        format!("{}{sig}", channel_label(ch)),
                        if s.radio_connected { p.green } else { p.dim },
                        p,
                    )
                    .into_any_element(),
                );
            }
            if let Some(slot) = s.running_slot {
                rows.push(
                    detail_row("Running", format!("Slot {slot}"), p.green, p).into_any_element(),
                );
            } else if let Some(sys) = &s.running_system_program {
                rows.push(detail_row("Running", sys.clone(), p.green, p).into_any_element());
            }
            if !s.smart_devices.is_empty() {
                rows.push(
                    detail_row(
                        "Smart devices",
                        format!("{} detected", s.smart_devices.len()),
                        p.text,
                        p,
                    )
                    .into_any_element(),
                );
            }

            // 8-slot program strip
            let mut strip = div().flex().flex_wrap().gap_1p5().w_full();
            for slot in &s.slots {
                let slot_num = slot.slot;
                let is_target = slot_num == target_slot;
                let is_running = s.running_slot == Some(slot_num);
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
                let subtitle = slot
                    .name
                    .as_deref()
                    .filter(|n| !n.is_empty())
                    .unwrap_or("Empty")
                    .to_owned();
                let tip = format!("Slot {slot_num}: {subtitle} (click to select upload target)");
                strip = strip.child(
                    div()
                        .id(("devices-slot", usize::from(slot_num)))
                        .flex_1()
                        .min_w(ui_px(84.))
                        .px_2()
                        .py_1p5()
                        .rounded_md()
                        .bg(bg)
                        .border(px(if is_target { 2. } else { 1. }))
                        .border_color(if is_target { p.accent } else { p.border })
                        .flex()
                        .flex_col()
                        .gap_0p5()
                        .cursor_pointer()
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(tip.clone()).build(w, cx)
                        })
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .justify_between()
                                .font_family(mono_font())
                                .text_size(ui_px(11.5))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(fg)
                                .child(format!("S{slot_num}"))
                                .when(is_target, |el| el.child("TARGET")),
                        )
                        .child(
                            div()
                                .text_size(ui_px(11.))
                                .text_color(if is_running { p.on_action } else { p.muted })
                                .truncate()
                                .child(subtitle),
                        )
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.deployment.set_slot(slot_num);
                            hub.model
                                .notify(format!("Upload target set to Slot {slot_num}"));
                            cx.notify();
                        })),
                );
            }
            rows.push(
                div()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .px_4()
                    .py_3()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .text_color(p.text)
                                    .child(format!("Program slots (target: Slot {target_slot})")),
                            )
                            .child(
                                div()
                                    .text_size(ui_px(11.5))
                                    .text_color(p.dim)
                                    .child("Click a slot to set upload target"),
                            ),
                    )
                    .child(strip)
                    .into_any_element(),
            );
        } else if v5.devices.is_empty() {
            rows.push(
                div()
                    .px_4()
                    .py_3()
                    .text_size(ui_px(13.))
                    .text_color(p.muted)
                    .child("Connect a VEX V5 Brain or V5 Controller over USB to inspect hardware status, slots, and serial ports.")
                    .into_any_element(),
            );
        }

        // USB serial ports list
        if !v5.devices.is_empty() {
            let mut ports = div().flex().flex_col().gap_1p5();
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
                        .px_2p5()
                        .py_1p5()
                        .rounded_md()
                        .bg(p.bg)
                        .border_1()
                        .border_color(p.border)
                        .text_size(ui_px(12.))
                        .child(icon(kind_glyph, p.muted))
                        .child(
                            div()
                                .flex_1()
                                .font_family(mono_font())
                                .text_color(p.text)
                                .truncate()
                                .child(dev.label()),
                        ),
                );
            }
            rows.push(
                div()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .px_4()
                    .py_3()
                    .child(
                        div()
                            .text_size(ui_px(11.5))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child("USB SERIAL PORTS"),
                    )
                    .child(ports)
                    .into_any_element(),
            );
        }

        if let Some(err) = &v5.last_error {
            rows.push(
                div()
                    .px_4()
                    .py_2()
                    .text_size(ui_px(12.))
                    .text_color(p.yellow)
                    .child(err.clone())
                    .into_any_element(),
            );
        }

        SectionBlock::new("V5 Brain", p)
            .description("Connected Brain status, telemetry radio link, USB serial ports, and program slots.")
            .rows(rows)
            .into_div()
    }
}
