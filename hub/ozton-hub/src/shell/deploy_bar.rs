//! Top-bar firmware Build, Upload, and Run action buttons.
use super::{
    commands::Command,
    context_menus::{command, header, toggle_command, MenuItem},
    popup_menus::popup_button,
    *,
};
use crate::{
    app::{
        commands::Action,
        deploy::{NextUpload, RunMode},
        keybindings::ShortcutAction,
    },
    theme::ui_px,
    ui::{icons::icon_sized, shortcut_hint, Button, ButtonSize},
};

impl Hub {
    pub(super) fn deploy_bar(&self, p: Palette, icon_only: bool, cx: &Context<Self>) -> Div {
        let m = &self.model;
        let icon_px = ButtonSize::Sm.icon_px();

        let build_blocked = m.build_blocked();
        let pipe_blocked = m.pipeline_blocked();
        let mode = m.prefs.run_mode;
        let build_tip = build_blocked.map_or_else(|| m.build_tooltip(), str::to_owned);
        let upload_tip = pipe_blocked.map_or_else(|| m.upload_tooltip(), str::to_owned);
        let run_blocked = m.run_blocked(mode);
        let run_tip = run_blocked.map_or_else(
            || m.run_tooltip(),
            |why| format!("{} · {why}", mode.label()),
        );

        let action_btn = |id: &'static str,
                          label: &'static str,
                          enabled: bool,
                          tip: String,
                          shortcut: ShortcutAction,
                          glyph: &'static str,
                          glyph_color: Rgba,
                          accent: Option<Rgba>,
                          command: Command| {
            let text_color = if !enabled {
                p.dim
            } else {
                accent.unwrap_or(p.text)
            };
            Button::Quiet
                .component_sized(id, ButtonSize::Sm, enabled, p)
                .accessibility_label(label)
                .when_else(
                    icon_only,
                    |el| el.w(ui_px(30.)).px_0(),
                    |el| el.px(ui_px(9.)),
                )
                .text_color(text_color)
                .when(enabled, |el| {
                    el.on_click(cx.listener(move |hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.menu = None;
                        hub.dispatch(command.clone(), window, cx);
                    }))
                })
                .when_else(
                    enabled,
                    |el| {
                        el.tooltip(shortcut_hint(
                            tip.clone(),
                            m.prefs.keybindings.display_for(shortcut),
                        ))
                    },
                    |el| el.tooltip(tip.clone()),
                )
                .child(icon_sized(glyph, glyph_color, icon_px))
                .when(!icon_only, |el| el.child(label))
                .when(
                    id == "top-upload"
                        && (!icon_only || m.deployment.next != NextUpload::default()),
                    |el| {
                        el.w_auto().child(
                            div()
                                .text_size(ui_px(11.))
                                .text_color(if m.deployment.next != NextUpload::default() {
                                    p.accent
                                } else {
                                    p.muted
                                })
                                .child(format!("· {}", m.deployment.upload_slot())),
                        )
                    },
                )
        };

        let menu = |id: &'static str, name: &'static str, items: fn(&Hub) -> Vec<MenuItem>| {
            popup_button(
                Button::Quiet
                    .component_sized(id, ButtonSize::Sm, true, p)
                    .accessibility_label(name)
                    .tooltip(name)
                    .px_0()
                    .w(ui_px(22.))
                    .child(icon_sized("down", p.muted, 12.)),
                Anchor::TopRight,
                items,
                p,
                cx,
            )
        };
        let divider = || div().w_px().h(ui_px(18.)).bg(p.border);
        div()
            .flex()
            .flex_none()
            .items_center()
            .bg(p.panel)
            .rounded_md()
            .border_1()
            .border_color(p.border)
            .child(action_btn(
                "top-build",
                "Build",
                build_blocked.is_none(),
                build_tip,
                ShortcutAction::BuildFirmware,
                "build",
                if build_blocked.is_none() {
                    p.muted
                } else {
                    p.dim
                },
                None,
                Command::Action(Action::Build),
            ))
            .child(divider())
            .child(action_btn(
                "top-upload",
                "Upload",
                pipe_blocked.is_none(),
                upload_tip,
                ShortcutAction::UploadFirmware,
                "upload",
                if pipe_blocked.is_none() {
                    p.muted
                } else {
                    p.dim
                },
                None,
                Command::UploadFirmware,
            ))
            .child(menu(
                "upload-options",
                "Next upload options",
                Self::upload_options,
            ))
            .child(divider())
            .child(action_btn(
                "top-run",
                mode.label(),
                run_blocked.is_none(),
                run_tip,
                ShortcutAction::RunFirmware,
                if icon_only && mode == RunMode::Connect {
                    "usb"
                } else {
                    "play"
                },
                if run_blocked.is_none() {
                    p.green
                } else {
                    p.dim
                },
                Some(p.green),
                Command::RunFirmware,
            ))
            .child(menu("run-options", "Run options", Self::run_options))
    }

    fn run_options(&self) -> Vec<MenuItem> {
        let mut items = vec![header(format!(
            "BUILD & UPLOAD TO SLOT {}",
            self.model.deployment.upload_slot()
        ))];
        for mode in [RunMode::Run, RunMode::Connect] {
            items.push(toggle_command(
                mode.label(),
                self.model.prefs.run_mode == mode,
                Command::RunWithMode(mode),
            ));
        }
        items
    }

    fn upload_options(&self) -> Vec<MenuItem> {
        let d = &self.model.deployment;
        let next = d.next;
        let mut items = vec![
            header(format!("NEXT UPLOAD OR RUN · SLOT {}", d.upload_slot())),
            toggle_command(
                "Use project settings",
                next == NextUpload::default(),
                Command::NextUpload(NextUpload::default()),
            ),
            MenuItem::Submenu(
                "Brain slot",
                (1..=8)
                    .map(|slot| {
                        toggle_command(
                            format!("Slot {slot}"),
                            d.upload_slot() == slot,
                            Command::NextUpload(NextUpload {
                                slot: (slot != d.target_slot()).then_some(slot),
                                ..next
                            }),
                        )
                    })
                    .collect(),
            ),
            MenuItem::Submenu(
                "Logging",
                [
                    (None, "Project settings"),
                    (Some(true), "Preset"),
                    (Some(false), "Off"),
                ]
                .into_iter()
                .map(|(logging, label)| {
                    toggle_command(
                        label,
                        next.logging == logging,
                        Command::NextUpload(NextUpload { logging, ..next }),
                    )
                    .enabled(logging != Some(true) || d.preset_available())
                })
                .collect(),
            ),
        ];
        if d.firmware.as_ref().is_some_and(|f| f.differential) {
            let cold = next.cold.unwrap_or(d.cold);
            items.push(toggle_command(
                "Refresh differential base",
                cold,
                Command::NextUpload(NextUpload {
                    cold: (cold == d.cold).then_some(!cold),
                    ..next
                }),
            ));
        }
        items.push(MenuItem::Separator);
        items.push(command(
            "Firmware settings",
            Some("chip"),
            None,
            Command::FirmwareSettings,
        ));
        items
    }
}
