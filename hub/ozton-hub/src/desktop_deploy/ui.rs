//! Native GPUI Firmware (Build & deploy) workspace with visual Brain slot grid.
use gpui::{prelude::*, *};
use gpui_component::input::InputState;
use ozton_v5::{ControllerLink, V5BrainSnapshot};

use super::format::{format_bytes, format_j2000, icon_label};
use crate::{
    desktop_shell::{Hub, icons::icon},
    theme::{Palette, mono_font, ui_px},
};

#[path = "builds_ui.rs"]
mod builds_ui;

fn battery_color(pct: u8, p: Palette) -> Rgba {
    if pct >= 40 {
        p.green
    } else if pct >= 20 {
        p.yellow
    } else {
        p.red
    }
}

fn slot_badge(label: &'static str, fg: Rgba, bg: Rgba) -> Div {
    div()
        .px_1p5()
        .py(ui_px(1.))
        .rounded_sm()
        .bg(bg)
        .text_size(ui_px(10.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(fg)
        .child(label)
}

impl Hub {
    pub(crate) fn deploy_view(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let Some(root) = self.model.deployment.root.clone() else {
            return centered_shell(
                div()
                    .p_8()
                    .rounded_xl()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .flex()
                    .flex_col()
                    .items_center()
                    .gap_3()
                    .child(icon("chip", p.accent))
                    .child(
                        div()
                            .text_size(ui_px(16.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("No robot project open"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(13.))
                            .text_color(p.dim)
                            .child("Open a Rust V5 application folder to configure profiles, inspect Brain slots, and stage builds."),
                    )
                    .child(
                        div()
                            .id("deploy-open-project")
                            .px_4()
                            .py_2()
                            .rounded_md()
                            .bg(p.accent)
                            .text_color(p.on_action)
                            .text_size(ui_px(13.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .cursor_pointer()
                            .child("Open project folder…")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.pick_project();
                                cx.notify();
                            })),
                    ),
            );
        };

        let search_input = self.ensure_deploy_search(window, cx);
        let search_text = search_input.read(cx).value().to_string();
        if self.model.deployment.build_search != search_text {
            self.model.deployment.build_search = search_text;
        }

        let live_blocked = self.model.field.usb_active() || self.model.terminal.busy();
        let busy = self.model.deployment.busy();
        let firmware = self.model.deployment.firmware.clone();
        let logging = self.model.deployment.logging;
        let logging_available = firmware.as_ref().is_some_and(|f| f.logging_available);
        let target_slot = self.model.deployment.target_slot();
        let cold = self.model.deployment.cold;
        let selected_id = self.model.deployment.selected.clone();
        let confirm_erase = self.model.deployment.confirm_erase_slot;
        let show_hw = self.model.deployment.show_hardware_details;
        let snap = self.model.v5.snapshot.clone();
        let v5_paused = self.model.v5.paused_for_io;
        let brain_ready = self.model.v5.brain_device().is_some()
            || snap.as_ref().is_some_and(|s| {
                matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless)
            });

        // Header section
        let header = div()
            .flex()
            .items_start()
            .justify_between()
            .flex_wrap()
            .gap_4()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1()
                    .min_w_0()
                    .child(
                        div()
                            .text_size(ui_px(22.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Firmware"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(13.))
                            .text_color(p.dim)
                            .child(match &firmware {
                                Some(fw) => format!(
                                    "{} · bin {} · thumbv7a-vex-v5",
                                    fw.package, fw.binary
                                ),
                                None => "Configure firmware profile, inspect V5 Brain slots, and manage staged builds.".to_owned(),
                            }),
                    )
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .pt_1()
                            .child(
                                div()
                                    .max_w(ui_px(560.))
                                    .truncate()
                                    .px_2()
                                    .py_0p5()
                                    .rounded_md()
                                    .bg(p.panel)
                                    .border_1()
                                    .border_color(p.border)
                                    .font_family(mono_font())
                                    .text_size(ui_px(11.))
                                    .text_color(p.muted)
                                    .child(root.display().to_string()),
                            )
                            .child(small_ghost_btn("deploy-copy-root", "copy", "Copy", p, cx, {
                                let path = root.display().to_string();
                                move |hub| {
                                    if crate::clipboard::set_text(&path) {
                                        hub.model.succeed("Project path copied");
                                    }
                                }
                            }))
                            .child(small_ghost_btn("deploy-open-root", "folder", "Open", p, cx, {
                                let path = root.clone();
                                move |_| crate::clipboard::open_folder(&path)
                            })),
                    ),
            )
            .child(profile_picker(logging, logging_available, busy, p, cx));

        // Brain slots visual grid card
        let slots_card = render_slots_card(
            snap.as_ref(),
            brain_ready,
            v5_paused,
            target_slot,
            cold,
            selected_id.is_some(),
            live_blocked,
            busy,
            confirm_erase,
            p,
            cx,
        );

        // Optional collapsible Brain & Smart Ports hardware panel
        let hw_card = snap
            .as_ref()
            .map(|s| render_hardware_card(s, show_hw, p, cx));

        // Busy progress bar
        let progress_banner = busy.then(|| {
            let stage = self.model.deployment.stage_label();
            let fraction = self.model.deployment.fraction();
            div()
                .flex()
                .flex_col()
                .gap_2()
                .p_3()
                .rounded_xl()
                .bg(p.panel)
                .border_1()
                .border_color(p.accent)
                .child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .min_w_0()
                                .child(icon("zap", p.accent))
                                .child(
                                    div()
                                        .text_size(ui_px(13.))
                                        .font_weight(FontWeight::MEDIUM)
                                        .text_color(p.text)
                                        .truncate()
                                        .child(stage),
                                ),
                        )
                        .child(
                            div()
                                .id("deploy-ui-cancel")
                                .px_2p5()
                                .py_1()
                                .rounded_md()
                                .border_1()
                                .border_color(p.danger)
                                .text_size(ui_px(12.))
                                .text_color(p.danger)
                                .cursor_pointer()
                                .hover(move |s| s.bg(p.raised))
                                .child("Cancel")
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.deployment.cancel();
                                    cx.notify();
                                })),
                        ),
                )
                .child(
                    div()
                        .w_full()
                        .h(ui_px(6.))
                        .rounded_full()
                        .bg(p.bg)
                        .overflow_hidden()
                        .child(
                            div()
                                .h_full()
                                .rounded_full()
                                .bg(p.accent)
                                .w(relative(fraction.unwrap_or(0.25).clamp(0.03, 1.0))),
                        ),
                )
        });

        // Staged builds card
        let builds_card =
            self.render_builds_card(&search_input, target_slot, live_blocked, busy, p, cx);

        // Status footer
        let status_text = if self.model.deployment.status.is_empty() {
            "Ready to build or deploy".to_owned()
        } else {
            self.model.deployment.status.clone()
        };
        let footer = div()
            .flex()
            .items_center()
            .justify_between()
            .flex_wrap()
            .gap_2()
            .px_1()
            .child(
                div()
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child(status_text),
            )
            .child(small_ghost_btn(
                "deploy-open-terminal",
                "terminal",
                "Full output in Terminal",
                p,
                cx,
                |hub| hub.model.terminal.reveal(),
            ));

        centered_shell(
            div()
                .flex()
                .flex_col()
                .gap_5()
                .w_full()
                .child(header)
                .children(progress_banner)
                .child(slots_card)
                .child(builds_card)
                .children(hw_card)
                .child(footer),
        )
    }

    fn ensure_deploy_search(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.deploy_search {
            return input.clone();
        }
        let initial = self.model.deployment.build_search.clone();
        let input = cx.new(|cx| {
            InputState::new(window, cx)
                .default_value(initial)
                .placeholder("Filter builds by name, rev, hash…")
        });
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.deploy_search = Some(input.clone());
        input
    }
}

fn centered_shell(content: Div) -> Div {
    div().w_full().flex().justify_center().py_4().px_4().child(
        div()
            .w_full()
            .max_w(ui_px(1080.))
            .flex()
            .flex_col()
            .gap_5()
            .child(content),
    )
}

fn profile_picker(
    logging: bool,
    logging_available: bool,
    busy: bool,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    let seg = |id: &'static str, label: &'static str, active: bool, enabled: bool, val: bool| {
        div()
            .id(id)
            .px_3()
            .py_1p5()
            .rounded_md()
            .text_size(ui_px(12.))
            .font_weight(if active {
                FontWeight::SEMIBOLD
            } else {
                FontWeight::MEDIUM
            })
            .bg(if active { p.accent } else { rgba(0) })
            .text_color(if active {
                p.on_action
            } else if enabled {
                p.muted
            } else {
                p.dimmer
            })
            .when(!enabled, |el| el.opacity(0.45))
            .when(enabled, |el| {
                el.cursor_pointer()
                    .when(!active, |el| {
                        el.hover(move |s| s.bg(p.raised).text_color(p.text))
                    })
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.deployment.logging = val;
                        cx.notify();
                    }))
            })
            .child(label)
    };

    div()
        .flex()
        .flex_col()
        .items_end()
        .gap_1()
        .child(
            div()
                .flex()
                .items_center()
                .gap_0p5()
                .p_0p5()
                .rounded_lg()
                .bg(p.panel)
                .border_1()
                .border_color(p.border)
                .child(seg("prof-comp", "Competition", !logging, !busy, false))
                .child(seg(
                    "prof-log",
                    "Logging",
                    logging,
                    !busy && logging_available,
                    true,
                )),
        )
        .child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.dim)
                .child(if logging_available {
                    "Build, Upload & Run buttons live in the top toolbar"
                } else {
                    "No logging feature in Cargo.toml"
                }),
        )
}

#[allow(clippy::too_many_arguments)]
fn render_slots_card(
    snap: Option<&V5BrainSnapshot>,
    brain_ready: bool,
    v5_paused: bool,
    target_slot: u8,
    cold: bool,
    has_selected_build: bool,
    live_blocked: bool,
    busy: bool,
    confirm_erase: Option<u8>,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    let conn_pill = if v5_paused {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .px_2p5()
            .py_1()
            .rounded_md()
            .bg(p.bg)
            .border_1()
            .border_color(p.yellow)
            .text_size(ui_px(12.))
            .text_color(p.yellow)
            .child(div().size(ui_px(7.)).rounded_full().bg(p.yellow))
            .child("Paused for active USB session")
    } else if let Some(s) = snap {
        let name = s
            .brain_name
            .as_deref()
            .filter(|n| !n.is_empty())
            .unwrap_or(&s.product);
        let batt = s
            .brain_battery_pct
            .map_or_else(String::new, |pct| format!(" · {pct}%"));
        let team = s
            .team_number
            .as_deref()
            .map_or_else(String::new, |t| format!(" · {t}"));
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .px_2p5()
            .py_1()
            .rounded_md()
            .bg(p.bg)
            .border_1()
            .border_color(p.border)
            .text_size(ui_px(12.))
            .text_color(p.text)
            .child(div().size(ui_px(7.)).rounded_full().bg(p.green))
            .child(format!("{name}{team}{batt}"))
    } else {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .px_2p5()
            .py_1()
            .rounded_md()
            .bg(p.bg)
            .border_1()
            .border_color(p.border)
            .text_size(ui_px(12.))
            .text_color(p.dim)
            .child(div().size(ui_px(7.)).rounded_full().bg(p.dimmer))
            .child("No Brain detected · plug in via USB")
    };

    let make_slot_row = |range: std::ops::RangeInclusive<u8>| {
        let mut row = div().flex().flex_wrap().gap_2p5().w_full();
        for slot_num in range {
            let slot_info = snap.map(|s| &s.slots[usize::from(slot_num - 1)]);
            let occupied = slot_info.is_some_and(|s| s.occupied);
            let is_running = snap.is_some_and(|s| s.running_slot == Some(slot_num));
            let is_target = slot_num == target_slot;

            let title = slot_info
                .and_then(|s| s.name.as_deref())
                .filter(|n| !n.is_empty())
                .map_or_else(
                    || {
                        if occupied {
                            format!("Program {slot_num}")
                        } else if snap.is_some() {
                            "Empty".to_owned()
                        } else {
                            "Unknown".to_owned()
                        }
                    },
                    str::to_owned,
                );

            let meta = if let Some(s) = slot_info.filter(|s| s.occupied) {
                let mut parts = Vec::new();
                if let Some(ide) = &s.ide {
                    parts.push(ide.clone());
                }
                if let Some(bytes) = s.bin_bytes {
                    parts.push(format_bytes(u64::from(bytes)));
                }
                if parts.is_empty() {
                    icon_label(s.icon_number).to_owned()
                } else {
                    parts.join(" · ")
                }
            } else if snap.is_some() {
                "Available slot".to_owned()
            } else {
                "Connect Brain".to_owned()
            };

            let sub_detail = slot_info.filter(|s| s.occupied).and_then(|s| {
                s.description
                    .clone()
                    .or_else(|| s.bin_timestamp.and_then(format_j2000))
            });

            row = row.child(
                div()
                    .id(("brain-slot-card", usize::from(slot_num)))
                    .flex_1()
                    .min_w(ui_px(200.))
                    .min_h(ui_px(96.))
                    .p_3()
                    .rounded_lg()
                    .bg(if is_target { p.raised } else { p.bg })
                    .border(px(if is_target { 2. } else { 1. }))
                    .border_color(if is_target {
                        p.accent
                    } else if is_running {
                        p.green
                    } else {
                        p.border
                    })
                    .when(!occupied && snap.is_some() && !is_target, |el| {
                        el.border_dashed()
                    })
                    .flex()
                    .flex_col()
                    .justify_between()
                    .gap_2()
                    .cursor_pointer()
                    .hover(move |s| {
                        if is_target {
                            s
                        } else {
                            s.border_color(p.outline)
                        }
                    })
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .gap_2()
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .child(
                                        div()
                                            .size(ui_px(24.))
                                            .rounded_md()
                                            .bg(if is_target {
                                                p.accent
                                            } else if is_running {
                                                p.green
                                            } else if occupied {
                                                p.panel
                                            } else {
                                                rgba(0)
                                            })
                                            .border_1()
                                            .border_color(if is_target {
                                                p.accent
                                            } else if is_running {
                                                p.green
                                            } else {
                                                p.border
                                            })
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .font_family(mono_font())
                                            .text_size(ui_px(12.))
                                            .font_weight(FontWeight::SEMIBOLD)
                                            .text_color(if is_target || is_running {
                                                p.on_action
                                            } else {
                                                p.text
                                            })
                                            .child(slot_num.to_string()),
                                    )
                                    .when(is_target, |el| {
                                        el.child(slot_badge("TARGET", p.on_action, p.accent))
                                    }),
                            )
                            .child(if is_running {
                                slot_badge("RUNNING", p.on_action, p.green)
                            } else if occupied {
                                slot_badge("USED", p.text, p.panel)
                            } else if snap.is_some() {
                                slot_badge("EMPTY", p.dim, p.panel)
                            } else {
                                slot_badge("OFFLINE", p.dimmer, p.panel)
                            }),
                    )
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_0p5()
                            .child(
                                div()
                                    .text_size(ui_px(13.))
                                    .font_weight(if occupied {
                                        FontWeight::SEMIBOLD
                                    } else {
                                        FontWeight::NORMAL
                                    })
                                    .text_color(if occupied || is_target { p.text } else { p.dim })
                                    .truncate()
                                    .child(title),
                            )
                            .child(
                                div()
                                    .font_family(mono_font())
                                    .text_size(ui_px(11.))
                                    .text_color(p.dim)
                                    .truncate()
                                    .child(meta),
                            )
                            .when_some(sub_detail, |el, detail| {
                                el.child(
                                    div()
                                        .text_size(ui_px(11.))
                                        .text_color(p.dimmer)
                                        .truncate()
                                        .child(detail),
                                )
                            }),
                    )
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.deployment.set_slot(slot_num);
                        cx.notify();
                    })),
            );
        }
        row
    };

    let target_occupied = snap.is_some_and(|s| s.slots[usize::from(target_slot - 1)].occupied);
    let can_upload = !busy && !live_blocked && has_selected_build;
    let can_ctrl = !busy && !live_blocked && brain_ready;

    let blocked_hint = if live_blocked {
        Some("Stop Live USB capture or terminal job to deploy or control slots.")
    } else if !has_selected_build {
        Some("Select or build a staged artifact below to upload.")
    } else {
        None
    };

    let erase_controls = if confirm_erase == Some(target_slot) {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .child(
                div()
                    .id("slot-erase-confirm")
                    .px_2p5()
                    .h(ui_px(32.))
                    .flex()
                    .items_center()
                    .rounded_md()
                    .bg(p.danger)
                    .text_color(p.on_danger)
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .cursor_pointer()
                    .child(format!("Confirm erase S{target_slot}"))
                    .on_click(cx.listener(|hub, _, _, cx| {
                        match hub.model.deployment.erase_target_slot() {
                            Ok(msg) => hub.model.succeed(msg),
                            Err(err) => hub.model.fail(err),
                        }
                        hub.model.v5.trigger_refresh();
                        cx.notify();
                    })),
            )
            .child(
                div()
                    .id("slot-erase-cancel")
                    .px_2p5()
                    .h(ui_px(32.))
                    .flex()
                    .items_center()
                    .rounded_md()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.raised)
                    .text_size(ui_px(12.))
                    .text_color(p.text)
                    .cursor_pointer()
                    .child("Cancel")
                    .on_click(cx.listener(|hub, _, _, cx| {
                        hub.model.deployment.confirm_erase_slot = None;
                        cx.notify();
                    })),
            )
    } else {
        div().child(action_btn(
            "slot-erase",
            "trash",
            "Erase",
            can_ctrl && target_occupied,
            Some(p.danger),
            p,
            cx,
            move |hub| {
                hub.model.deployment.confirm_erase_slot = Some(target_slot);
            },
        ))
    };

    div()
        .p_4()
        .rounded_xl()
        .bg(p.panel)
        .border_1()
        .border_color(p.border)
        .flex()
        .flex_col()
        .gap_3p5()
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .flex_wrap()
                .gap_2()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(icon("brain", p.accent))
                        .child(
                            div()
                                .text_size(ui_px(15.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("Brain slots"),
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(conn_pill)
                        .child(small_ghost_btn("slots-refresh", "refresh", "Refresh", p, cx, |hub| {
                            hub.model.v5.trigger_refresh();
                        })),
                ),
        )
        .child(
            div()
                .flex()
                .flex_col()
                .gap_2p5()
                .child(make_slot_row(1..=4))
                .child(make_slot_row(5..=8)),
        )
        .child(div().h_px().bg(p.border))
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .flex_wrap()
                .gap_3()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .flex_wrap()
                        .gap_2()
                        .child(
                            div()
                                .px_2p5()
                                .h(ui_px(32.))
                                .flex()
                                .items_center()
                                .rounded_md()
                                .bg(p.bg)
                                .border_1()
                                .border_color(p.border)
                                .font_family(mono_font())
                                .text_size(ui_px(12.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child(format!("Target: Slot {target_slot}")),
                        )
                        .child(
                            div()
                                .id("toggle-cold-upload")
                                .flex()
                                .items_center()
                                .gap_1p5()
                                .px_2p5()
                                .h(ui_px(32.))
                                .rounded_md()
                                .border_1()
                                .border_color(if cold { p.accent } else { p.border })
                                .bg(if cold { p.raised } else { p.bg })
                                .text_size(ui_px(12.))
                                .text_color(if cold { p.text } else { p.muted })
                                .cursor_pointer()
                                .tooltip(|w, cx| {
                                    gpui_component::tooltip::Tooltip::new(
                                        "Send a fresh differential base binary instead of a small patch",
                                    )
                                    .build(w, cx)
                                })
                                .child(div().size(ui_px(8.)).rounded_sm().border_1().border_color(
                                    if cold { p.accent } else { p.outline },
                                ).when(cold, |el| el.bg(p.accent)))
                                .child("Full cold upload")
                                .on_click(cx.listener(|hub, _, _, cx| {
                                    hub.model.deployment.cold = !hub.model.deployment.cold;
                                    cx.notify();
                                })),
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .flex_wrap()
                        .gap_2()
                        .child(
                            div()
                                .id("slot-upload-selected")
                                .flex()
                                .items_center()
                                .gap_1p5()
                                .px_3p5()
                                .h(ui_px(32.))
                                .rounded_md()
                                .bg(if can_upload { p.accent } else { p.raised })
                                .text_color(if can_upload { p.on_action } else { p.dim })
                                .text_size(ui_px(12.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .when(!can_upload, |el| el.opacity(0.5))
                                .when(can_upload, |el| {
                                    el.cursor_pointer().on_click(cx.listener(|hub, _, _, cx| {
                                        hub.model.deployment.launch_upload_selected();
                                        cx.notify();
                                    }))
                                })
                                .child(icon(
                                    "upload",
                                    if can_upload { p.on_action } else { p.dim },
                                ))
                                .child(format!("Upload to Slot {target_slot}")),
                        )
                        .child(action_btn(
                            "slot-run",
                            "play",
                            "Run",
                            can_ctrl,
                            Some(p.green),
                            p,
                            cx,
                            |hub| {
                                match hub.model.deployment.run_target_slot() {
                                    Ok(msg) => hub.model.succeed(msg),
                                    Err(err) => hub.model.fail(err),
                                }
                                hub.model.v5.trigger_refresh();
                            },
                        ))
                        .child(action_btn(
                            "slot-stop",
                            "stop",
                            "Stop",
                            can_ctrl,
                            None,
                            p,
                            cx,
                            |hub| {
                                match hub.model.deployment.stop_target_slot() {
                                    Ok(msg) => hub.model.succeed(msg),
                                    Err(err) => hub.model.fail(err),
                                }
                                hub.model.v5.trigger_refresh();
                            },
                        ))
                        .child(erase_controls),
                ),
        )
        .when_some(blocked_hint, |el, msg| {
            el.child(div().text_size(ui_px(12.)).text_color(p.dim).child(msg))
        })
}

fn render_hardware_card(snap: &V5BrainSnapshot, open: bool, p: Palette, cx: &Context<Hub>) -> Div {
    let summary = format!(
        "{} smart device(s){}{}",
        snap.smart_devices.len(),
        snap.vexos_version
            .as_deref()
            .map_or_else(String::new, |v| format!(" · VEXos {v}")),
        snap.event_log_count
            .map_or_else(String::new, |c| format!(" · {c} events")),
    );

    let mut card = div()
        .rounded_xl()
        .bg(p.panel)
        .border_1()
        .border_color(p.border)
        .overflow_hidden()
        .child(
            div()
                .id("deploy-hw-toggle")
                .flex()
                .items_center()
                .justify_between()
                .h(ui_px(44.))
                .px_4()
                .cursor_pointer()
                .hover(move |s| s.bg(p.raised))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(icon(if open { "down" } else { "right" }, p.dim))
                        .child(
                            div()
                                .text_size(ui_px(13.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("Brain & smart ports"),
                        ),
                )
                .child(
                    div()
                        .font_family(mono_font())
                        .text_size(ui_px(11.))
                        .text_color(p.dim)
                        .child(summary),
                )
                .on_click(cx.listener(|hub, _, _, cx| {
                    hub.model.deployment.show_hardware_details =
                        !hub.model.deployment.show_hardware_details;
                    cx.notify();
                })),
        );

    if open {
        let mut facts = div().flex().flex_wrap().gap_3();
        let fact = |label: &'static str, value: String, color: Rgba| {
            div()
                .min_w(ui_px(140.))
                .p_2p5()
                .rounded_lg()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .flex()
                .flex_col()
                .gap_0p5()
                .child(div().text_size(ui_px(10.)).text_color(p.dim).child(label))
                .child(
                    div()
                        .font_family(mono_font())
                        .text_size(ui_px(12.))
                        .font_weight(FontWeight::MEDIUM)
                        .text_color(color)
                        .child(value),
                )
        };
        if let Some(pct) = snap.brain_battery_pct {
            facts = facts.child(fact(
                "BRAIN BATTERY",
                if snap.brain_charging {
                    format!("{pct}% charging")
                } else {
                    format!("{pct}%")
                },
                battery_color(pct, p),
            ));
        }
        if let Some(pct) = snap.controller_battery_pct {
            facts = facts.child(fact(
                "CONTROLLER BATTERY",
                format!("{pct}%"),
                battery_color(pct, p),
            ));
        }
        if let Some(ssn) = snap.serial_number {
            facts = facts.child(fact("SERIAL NUMBER", format!("{ssn:#010X}"), p.text));
        }
        if let Some(v) = &snap.cpu0_version {
            facts = facts.child(fact("CPU0", v.clone(), p.text));
        }
        if let Some(v) = &snap.cpu1_version {
            facts = facts.child(fact("CPU1", v.clone(), p.text));
        }
        if let Some(v) = &snap.touch_version {
            facts = facts.child(fact("TOUCH", v.clone(), p.text));
        }

        let mut body = div()
            .p_4()
            .border_t_1()
            .border_color(p.border)
            .flex()
            .flex_col()
            .gap_3()
            .child(facts);

        if !snap.smart_devices.is_empty() {
            let mut ports = div().flex().flex_wrap().gap_2();
            for dev in &snap.smart_devices {
                let port_label = match dev.port {
                    22 => "ADI".to_owned(),
                    23 => "BAT".to_owned(),
                    n => format!("P{n}"),
                };
                ports = ports.child(
                    div()
                        .min_w(ui_px(165.))
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_2()
                        .px_2p5()
                        .py_1p5()
                        .rounded_md()
                        .bg(p.bg)
                        .border_1()
                        .border_color(p.border)
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .min_w_0()
                                .child(
                                    div()
                                        .font_family(mono_font())
                                        .text_size(ui_px(11.))
                                        .font_weight(FontWeight::SEMIBOLD)
                                        .text_color(p.accent)
                                        .child(port_label),
                                )
                                .child(
                                    div()
                                        .text_size(ui_px(12.))
                                        .text_color(p.text)
                                        .truncate()
                                        .child(dev.kind.clone()),
                                ),
                        )
                        .child(
                            div()
                                .font_family(mono_font())
                                .text_size(ui_px(10.))
                                .text_color(p.dim)
                                .child(format!("v{}", dev.version)),
                        ),
                );
            }
            body = body.child(ports);
        }
        card = card.child(body);
    }
    card
}

fn action_btn(
    id: &'static str,
    glyph: &'static str,
    label: &'static str,
    enabled: bool,
    tint: Option<Rgba>,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    let fg = if enabled {
        tint.unwrap_or(p.text)
    } else {
        p.dim
    };
    div()
        .id(id)
        .flex()
        .items_center()
        .gap_1p5()
        .px_2p5()
        .h(ui_px(32.))
        .rounded_md()
        .bg(p.raised)
        .border_1()
        .border_color(p.border)
        .text_size(ui_px(12.))
        .font_weight(FontWeight::MEDIUM)
        .text_color(fg)
        .when(!enabled, |el| el.opacity(0.45))
        .when(enabled, |el| {
            el.cursor_pointer()
                .hover(move |s| s.border_color(p.outline))
                .on_click(cx.listener(move |hub, _, _, cx| {
                    on_click(hub);
                    cx.notify();
                }))
        })
        .child(if glyph == "play" {
            crate::desktop_shell::icons::play_icon(fg, 12.).into_any_element()
        } else {
            icon(glyph, fg).into_any_element()
        })
        .child(label)
}

pub(super) fn small_ghost_btn(
    id: &'static str,
    glyph: &'static str,
    label: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .flex()
        .items_center()
        .gap_1p5()
        .px_2()
        .h(ui_px(28.))
        .rounded_md()
        .cursor_pointer()
        .text_size(ui_px(12.))
        .text_color(p.muted)
        .hover(move |s| s.bg(p.raised).text_color(p.text))
        .child(icon(glyph, p.dim))
        .child(label)
        .on_click(cx.listener(move |hub, _, _, cx| {
            on_click(hub);
            cx.notify();
        }))
}
