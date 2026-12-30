//! Top-bar firmware Build, Upload, and Run action buttons.
use super::{commands::Command, *};
mod panels;
use crate::{
    app::{commands::Action, deploy::RunMode, keybindings::ShortcutAction},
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
                .when(id == "top-upload" && !icon_only, |el| {
                    el.child(
                        div()
                            .text_size(ui_px(11.))
                            .px_1()
                            .rounded_sm()
                            .bg(p.raised)
                            .text_color(p.muted)
                            .child(m.deployment.target_slot().to_string()),
                    )
                })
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
            .child(self.firmware_popover(false, p, cx))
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
            .child(self.firmware_popover(true, p, cx))
    }
}
