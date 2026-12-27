//! V5 Brain hardware inspection and USB serial ports.
use gpui::{prelude::*, *};
use ozton_v5::{ControllerLink, DeviceKind};

use super::{detail_row, status_pill};
use crate::{
    shell::{commands::Command, Hub, Page},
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
        let brain_via_ctrl = snap
            .is_some_and(|s| matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless));
        let brain_connected = v5.brain_device().is_some() || brain_via_ctrl;
        let refreshing = v5.refreshing();

        let (status_label, status_color) = if v5.paused_for_io {
            ("Serial busy", p.yellow)
        } else if brain_connected {
            ("Connected", p.green)
        } else if v5.controller_device().is_some() {
            ("Controller USB · no Brain link", p.yellow)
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
                                .child("Deploy firmware")
                                .on_click(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::Navigate(Page::Deploy), window, cx);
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
            if let Some(link) = super::brain_link_label(s.link) {
                rows.push(detail_row("Connection", link.into(), p.text, p).into_any_element());
            }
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
            rows.extend(super::hardware::brain_hardware_rows(s, p));
        } else if v5.devices.is_empty() {
            rows.push(
                div()
                    .px_4()
                    .py_3()
                    .text_size(ui_px(13.))
                    .text_color(p.muted)
                    .child("Connect a V5 Brain by USB, or connect a V5 Controller by USB and link it to the Brain.")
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

        SectionBlock::new("Robot connections", p)
            .description("Use Brain USB for telemetry and uploads, or a linked V5 Controller for wireless uploads.")
            .rows(rows)
            .into_div()
    }
}
