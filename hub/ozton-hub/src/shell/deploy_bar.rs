//! Top-bar firmware Build, Upload, and Run action buttons.
use super::{commands::Command, *};
use crate::{
    app::{commands::Action, keybindings::ShortcutAction},
    theme::ui_px,
    ui::{icons::icon_sized, tooltip, tooltip_with_kbd, Button, ButtonGroup, ButtonSize},
};

impl Hub {
    pub(super) fn deploy_bar(&self, p: Palette, icon_only: bool, cx: &Context<Self>) -> Div {
        let m = &self.model;
        let icon_px = ButtonSize::Sm.icon_px();

        if let Some(build) = m.active_build() {
            let sim_tab = build.sim_tab;
            let cancel_tip = if sim_tab.is_some() {
                "Cancel simulation build"
            } else {
                "Cancel firmware operation"
            };
            return ButtonGroup::new(p)
                .active(true)
                .bg(p.panel)
                .child(
                    ButtonGroup::item_sized(
                        Button::Quiet,
                        "deploy-progress",
                        ButtonSize::Sm,
                        true,
                        p,
                    )
                    .when(icon_only, |el| el.w(ui_px(30.)).px_0())
                    .text_color(p.accent)
                    .tooltip(tooltip_with_kbd(
                        "Show terminal output",
                        m.prefs
                            .keybindings
                            .display_for(ShortcutAction::ToggleTerminal),
                        p,
                    ))
                    .on_click(cx.listener(|hub, _, _, cx| {
                        hub.model.terminal.reveal();
                        cx.notify();
                    }))
                    .child(icon_sized("terminal", p.accent, icon_px))
                    .when(!icon_only, |el| el.child(build.label)),
                )
                .child(
                    ButtonGroup::item_sized(
                        Button::Quiet,
                        "deploy-cancel",
                        ButtonSize::Sm,
                        true,
                        p,
                    )
                    .when(icon_only, |el| el.w(ui_px(30.)).px_0())
                    .text_color(p.danger)
                    .tooltip(tooltip(cancel_tip))
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(Command::CancelBuild(sim_tab), window, cx);
                        cx.notify();
                    }))
                    .child(icon_sized("stop", p.red, icon_px))
                    .when(!icon_only, |el| el.child("Cancel")),
                )
                .into_div();
        }

        let build_blocked = m.build_blocked();
        let pipe_blocked = m.pipeline_blocked();
        let build_tip = build_blocked.map_or_else(|| m.build_tooltip(), str::to_owned);
        let upload_tip = pipe_blocked.map_or_else(|| m.upload_tooltip(), str::to_owned);
        let run_tip = pipe_blocked.map_or_else(|| m.run_tooltip(), str::to_owned);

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
            ButtonGroup::item_sized(Button::Quiet, id, ButtonSize::Sm, enabled, p)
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
                        el.tooltip(tooltip_with_kbd(
                            tip.clone(),
                            m.prefs.keybindings.display_for(shortcut),
                            p,
                        ))
                    },
                    |el| el.tooltip(tooltip(tip.clone())),
                )
                .child(icon_sized(glyph, glyph_color, icon_px))
                .when(!icon_only, |el| el.child(label))
        };

        ButtonGroup::new(p)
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
            .child(action_btn(
                "top-run",
                "Upload & Run",
                pipe_blocked.is_none(),
                run_tip,
                ShortcutAction::RunFirmware,
                "play",
                if pipe_blocked.is_none() {
                    p.green
                } else {
                    p.dim
                },
                Some(p.green),
                Command::RunFirmware,
            ))
            .into_div()
    }
}
