//! Native GPUI Firmware (Build & deploy) workspace with visual Brain slot grid.
use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, input::InputState, Disableable};
use ozton_v5::V5BrainSnapshot;

use super::{
    format::{format_bytes, format_j2000, icon_label},
    selection::FirmwareView,
};
use crate::{
    app::commands::Action,
    shell::{commands::Command, Hub},
    theme::{mono_font, ui_px, Palette},
    ui::{self as controls, icons::icon, Button},
};

#[path = "builds_ui.rs"]
mod builds_ui;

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
                            .child("Open a Rust V5 application folder to configure its build, stage artifacts, and deploy to a Brain."),
                    )
                    .child(
                        Button::Primary
                            .component("deploy-open-project", true, p)
                            .child("Open project folder…")
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.dispatch(Command::Action(Action::Open), window, cx);
                            })),
                    ),
            );
        };

        let search_input = self.ensure_deploy_search(window, cx);
        let search_text = search_input.read(cx).value().to_string();
        if self.model.deployment.build_search != search_text {
            self.model.deployment.build_search = search_text;
        }

        let live_blocked = self.model.field.usb_active()
            || self.model.terminal.busy()
            || self.model.sim_building();
        let busy = self.model.deployment.busy();
        let firmware = self.model.deployment.firmware.clone();
        let target_slot = self.model.deployment.target_slot();
        let cold = self.model.deployment.cold;
        let view = self.model.deployment.view;
        let selected = self.model.deployment.selected_build();
        let confirm_erase = self.model.deployment.confirm_erase_slot;
        let snap = self.model.v5.verified_snapshot().cloned();
        let v5_paused = self.model.v5.paused_for_io;
        let connection_error = self.model.v5.deployment_port().err().map(|e| e.0);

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
                                    "{}    bin {}    thumbv7a-vex-v5",
                                    fw.package, fw.binary
                                ),
                                None => "Build firmware, stage artifacts, and deploy to a Brain."
                                    .to_owned(),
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
                            .child(small_ghost_btn(
                                "deploy-copy-root",
                                "copy",
                                "Copy",
                                p,
                                cx,
                                {
                                    let path = root.display().to_string();
                                    move |hub, cx| {
                                        crate::clipboard::set_text(cx, &path);
                                        hub.model.succeed("Project path copied");
                                    }
                                },
                            ))
                            .child(small_ghost_btn(
                                "deploy-open-root",
                                "folder",
                                "Open",
                                p,
                                cx,
                                {
                                    let path = root.clone();
                                    move |_, cx| cx.open_with_system(&path)
                                },
                            )),
                    ),
            );

        let navigation = controls::segmented_choices(
            "firmware-view",
            &[
                (FirmwareView::Build, "Next build"),
                (FirmwareView::Staged, "Staged builds"),
                (FirmwareView::Programs, "Brain programs"),
            ],
            view,
            p,
            cx,
            |hub: &mut Hub, next| {
                hub.model.deployment.view = next;
                hub.model.deployment.confirm_erase_slot = None;
                hub.model.deployment.confirm_clean = false;
            },
        );
        let content = div()
            .flex()
            .flex_col()
            .gap_4()
            .when(view == FirmwareView::Build, |el| {
                el.child(self.firmware_project_settings(p, cx))
            })
            .when(view == FirmwareView::Staged, |el| {
                el.child(self.render_builds_card(&search_input, p, cx))
            })
            .when(view != FirmwareView::Build, |el| {
                el.child(render_slots_card(
                    snap.as_ref(),
                    connection_error,
                    v5_paused,
                    target_slot,
                    cold,
                    self.model
                        .project
                        .as_ref()
                        .is_some_and(|p| p.firmware.cold_upload.is_none()),
                    selected,
                    view == FirmwareView::Staged,
                    self.model.staged_upload_blocked(None),
                    live_blocked,
                    busy,
                    confirm_erase,
                    p,
                    cx,
                ))
            });
        // Status footer
        let status_text = if self.model.deployment.status.is_empty() {
            match view {
                FirmwareView::Build => self.model.build_blocked().unwrap_or("Ready to build"),
                FirmwareView::Staged => "Uploads use the selected build as saved.",
                FirmwareView::Programs => "Program controls use the selected Brain slot.",
            }
            .to_owned()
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
                |hub, _| hub.model.terminal.reveal(),
            ));

        centered_shell(
            div()
                .flex()
                .flex_col()
                .gap_5()
                .w_full()
                .child(header)
                .child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .flex_wrap()
                        .gap_2()
                        .child(navigation)
                        .child(
                            Button::Secondary
                                .component(
                                    "firmware-save-project",
                                    Action::Save.enabled(&self.model),
                                    p,
                                )
                                .label("Save project")
                                .on_click(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::Action(Action::Save), window, cx);
                                })),
                        ),
                )
                .child(content)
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

#[allow(clippy::too_many_arguments)]
fn render_slots_card(
    snap: Option<&V5BrainSnapshot>,
    connection_error: Option<&'static str>,
    v5_paused: bool,
    target_slot: u8,
    cold: bool,
    inherited: bool,
    selected: Option<&super::Artifact>,
    staged: bool,
    upload_reason: Option<&'static str>,
    live_blocked: bool,
    busy: bool,
    confirm_erase: Option<u8>,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    let snap = snap.filter(|_| connection_error.is_none() || v5_paused);
    let conn_pill = if v5_paused {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .text_size(ui_px(13.))
            .text_color(p.yellow)
            .child("Serial port busy")
    } else if let Some(s) = snap {
        let name = s
            .brain_name
            .as_deref()
            .filter(|n| !n.is_empty())
            .unwrap_or(&s.product);
        let route = crate::workspaces::devices::brain_link_label(s.link).unwrap_or("Verified link");
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .text_size(ui_px(13.))
            .text_color(p.text)
            .child(icon("brain", p.green))
            .child(format!("{name} · {route}"))
    } else {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .text_size(ui_px(13.))
            .text_color(p.dim)
            .child("No verified deployment target")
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
                            format!("Slot {slot_num}")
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
                String::new()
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
                    .when(snap.is_some(), |el| el.min_h(ui_px(96.)))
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
                    .map(|el| controls::interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(is_target)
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
                                        el.child(
                                            div()
                                                .text_size(ui_px(12.))
                                                .font_weight(FontWeight::MEDIUM)
                                                .text_color(p.accent)
                                                .child("Target"),
                                        )
                                    }),
                            )
                            .when(is_running, |el| {
                                el.child(
                                    div()
                                        .text_size(ui_px(12.))
                                        .text_color(p.green)
                                        .child("Running"),
                                )
                            }),
                    )
                    .when(snap.is_some(), |el| {
                        el.child(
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
                                        .text_color(if occupied || is_target {
                                            p.text
                                        } else {
                                            p.dim
                                        })
                                        .truncate()
                                        .child(title),
                                )
                                .when(!meta.is_empty(), |el| {
                                    el.child(
                                        div()
                                            .font_family(mono_font())
                                            .text_size(ui_px(12.))
                                            .text_color(p.dim)
                                            .truncate()
                                            .child(meta),
                                    )
                                })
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
                    })
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(Command::SetFirmwareSlot(slot_num), window, cx);
                    })),
            );
        }
        row
    };

    let target_occupied = snap.is_some_and(|s| s.slots[usize::from(target_slot - 1)].occupied);
    let can_upload = upload_reason.is_none() && selected.is_some();
    let selected_id = selected.map(|a| a.id.clone());
    let can_ctrl = !busy && !live_blocked && connection_error.is_none();

    let blocked_hint = if staged {
        upload_reason
    } else if live_blocked {
        Some("Stop Live USB capture or terminal job to deploy or control slots.")
    } else {
        connection_error
    };

    let can_erase = can_ctrl && target_occupied;
    let erase_controls = if can_erase && confirm_erase == Some(target_slot) {
        div()
            .flex()
            .items_center()
            .gap_1p5()
            .child(
                Button::Destructive
                    .component("slot-erase-confirm", true, p)
                    .child(format!("Confirm erase S{target_slot}"))
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(Command::EraseBrainSlot, window, cx);
                    })),
            )
            .child(
                Button::Secondary
                    .component("slot-erase-cancel", true, p)
                    .child("Cancel")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(Command::CancelEraseSlot, window, cx);
                    })),
            )
    } else {
        div().child(action_btn(
            "slot-erase",
            icon("trash", if can_erase { p.danger } else { p.muted }),
            "Erase",
            can_erase,
            p,
            cx,
            move |hub, window, cx| {
                hub.dispatch(Command::ConfirmEraseSlot(target_slot), window, cx);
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
                                .child(if staged {
                                    "Upload destination"
                                } else {
                                    "Program controls"
                                }),
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .flex_wrap()
                        .child(conn_pill)
                        .child(small_ghost_btn(
                            "slots-refresh",
                            "refresh",
                            "Recheck",
                            p,
                            cx,
                            |hub, _| {
                                hub.model.v5.trigger_refresh();
                            },
                        ))
                        .child(small_ghost_btn(
                            "slots-devices",
                            "usb",
                            "Inspect connection",
                            p,
                            cx,
                            |hub, _| {
                                hub.show_brain_devices();
                            },
                        )),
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
        .when(staged, |el| {
            el.when_some(selected, |el, a| {
                let channels = a
                    .enabled_features
                    .iter()
                    .filter_map(|f| f.split_once("/log-").map(|(_, name)| name))
                    .collect::<Vec<_>>();
                let details = if channels.is_empty() {
                    if a.logging {
                        "Logging preset".to_owned()
                    } else {
                        "No logging features recorded".to_owned()
                    }
                } else {
                    format!("{} channels · {}", channels.len(), channels.join(", "))
                };
                el.child(div().text_color(p.text).child(format!(
                    "{} · {} → Slot {target_slot}",
                    a.firmware.binary, a.id
                )))
                .child(
                    div()
                        .text_color(p.muted)
                        .text_size(ui_px(13.))
                        .child(details),
                )
            })
        })
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .flex_wrap()
                .when(
                    staged && selected.is_some_and(|a| a.firmware.differential),
                    |el| {
                        el.child(
                            Checkbox::new("toggle-cold-upload")
                                .disabled(busy)
                                .checked(cold)
                                .label(if inherited {
                                    "Always refresh differential base · app default"
                                } else {
                                    "Always refresh differential base · project"
                                })
                                .on_change(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::ToggleColdUpload, window, cx);
                                })),
                        )
                    },
                )
                .when(staged, |el| {
                    el.child(
                        Button::Primary
                            .component("slot-upload-selected", can_upload, p)
                            .label(format!("Upload to slot {target_slot}"))
                            .when(can_upload, |el| {
                                el.on_click(cx.listener(move |hub, _, window, cx| {
                                    hub.dispatch(
                                        Command::UploadStaged(selected_id.clone()),
                                        window,
                                        cx,
                                    );
                                }))
                            }),
                    )
                })
                .when(!staged, |el| {
                    el.child(action_btn(
                        "slot-run",
                        icon("play", if can_ctrl { p.green } else { p.muted }),
                        "Run",
                        can_ctrl,
                        p,
                        cx,
                        |hub, window, cx| {
                            hub.dispatch(Command::RunBrainSlot, window, cx);
                        },
                    ))
                    .child(action_btn(
                        "slot-stop",
                        icon("stop", if can_ctrl { p.text } else { p.muted }),
                        "Stop",
                        can_ctrl,
                        p,
                        cx,
                        |hub, window, cx| {
                            hub.dispatch(Command::StopBrainSlot, window, cx);
                        },
                    ))
                    .child(erase_controls)
                }),
        )
        .when_some(blocked_hint, |el, msg| {
            el.child(div().text_size(ui_px(12.)).text_color(p.dim).child(msg))
        })
}

fn action_btn(
    id: &'static str,
    glyph: impl IntoElement,
    label: &'static str,
    enabled: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, enabled, p)
        .when(enabled, |el| {
            el.on_click(cx.listener(move |hub, _, window, cx| {
                on_click(hub, window, cx);
                cx.notify();
            }))
        })
        .child(glyph)
        .child(label)
}

pub(super) fn small_ghost_btn(
    id: &'static str,
    glyph: &'static str,
    label: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &gpui::App) + 'static,
) -> gpui_component::button::Button {
    Button::Quiet
        .component(id, true, p)
        .child(icon(glyph, p.dim))
        .child(label)
        .on_click(cx.listener(move |hub, _, _, cx| {
            on_click(hub, cx);
            cx.notify();
        }))
}
