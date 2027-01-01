//! T3 Code-style pop-out Settings modal (ported from `AppRouteModal.tsx` and `_chat.settings.tsx`).
mod about {
    use gpui::{prelude::*, *};

    use super::primitives::{outline_btn, section_block, setting_row};
    use crate::{shell::Hub, theme::Palette, ui::icons::brand};

    impl Hub {
        pub(super) fn render_about_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
            let version = env!("CARGO_PKG_VERSION");
            let platform = format!("{} · {}", std::env::consts::OS, std::env::consts::ARCH);
            let logo = div()
                .flex()
                .flex_col()
                .gap_3()
                .child(brand(p.is_light, 32.))
                .child(
                    div()
                        .text_color(p.muted)
                        .child("Robotics engineering workspace for VEX V5"),
                );

            let details = section_block(
                "Application",
                None,
                vec![
                    setting_row(
                        "Version",
                        format!("Ozton Hub {version}"),
                        self.settings.highlighted_id == Some("about-version"),
                        outline_btn(
                            "copy-hub-version",
                            Some("copy"),
                            "Copy version",
                            true,
                            p,
                            cx,
                            move |_, _, cx| {
                                crate::clipboard::set_text(
                                    cx,
                                    &format!(
                                        "Ozton Hub {version} ({}/{})",
                                        std::env::consts::OS,
                                        std::env::consts::ARCH
                                    ),
                                );
                            },
                        ),
                        p,
                    )
                    .into_any_element(),
                    setting_row(
                        "Platform",
                        platform,
                        false,
                        outline_btn(
                            "hub-releases",
                            Some("external-link"),
                            "Releases",
                            true,
                            p,
                            cx,
                            |_, _, cx| {
                                cx.open_url("https://github.com/gmhs-robotics/ozton/releases");
                            },
                        ),
                        p,
                    )
                    .into_any_element(),
                    setting_row(
                        "Source and license",
                        "MIT or Apache 2.0 · Garces Memorial Robotics, team 28002A",
                        false,
                        outline_btn(
                            "hub-source",
                            Some("external-link"),
                            "Source code",
                            true,
                            p,
                            cx,
                            |_, _, cx| {
                                cx.open_url("https://github.com/gmhs-robotics/ozton");
                            },
                        ),
                        p,
                    )
                    .into_any_element(),
                ],
                p,
            );
            div()
                .flex()
                .flex_col()
                .w_full()
                .gap_4()
                .child(logo)
                .child(details)
        }
    }
}
mod agents;
pub(crate) mod appearance;
mod commands {
    use crate::shell::Hub;

    #[derive(Clone, Copy)]
    pub(crate) enum PreferenceCommand {
        ReopenProject,
        ClearRecentProjects,
        ResetPanelSizes,
        Projection(bool),
        PreviewField,
        SurfaceDetail,
        Reflections,
        Shadows,
        FullCad,
        RenderStats,
    }

    impl PreferenceCommand {
        pub(crate) const PALETTE: &'static [(&'static str, Self)] = &[
            (
                "Toggle reopening the last project on launch",
                Self::ReopenProject,
            ),
            ("Clear recent projects", Self::ClearRecentProjects),
            ("Reset workspace panel sizes", Self::ResetPanelSizes),
            ("Set default camera to orthographic", Self::Projection(true)),
            ("Set default camera to perspective", Self::Projection(false)),
            ("Toggle field in Robot preview", Self::PreviewField),
            ("Toggle surface detail textures", Self::SurfaceDetail),
            ("Toggle rendering reflections", Self::Reflections),
            ("Toggle rendering shadows", Self::Shadows),
            ("Toggle full CAD geometry", Self::FullCad),
            ("Toggle render statistics", Self::RenderStats),
        ];

        pub(crate) fn enabled(self, hub: &Hub) -> bool {
            let prefs = &hub.model.prefs;
            match self {
                Self::ClearRecentProjects => !prefs.recent.is_empty(),
                Self::ResetPanelSizes => {
                    prefs.nav_width.is_some()
                        || prefs.inspector_width.is_some()
                        || prefs.robot_inspector_width.is_some()
                        || prefs.terminal_height.is_some()
                        || prefs.split_ratio.is_some()
                }
                _ => true,
            }
        }
    }

    impl Hub {
        pub(crate) fn dispatch_preference(&mut self, command: PreferenceCommand) {
            use PreferenceCommand as P;
            let prefs = &mut self.model.prefs;
            match command {
                P::ReopenProject => prefs.reopen_last_project = Some(!prefs.reopen_last_project()),
                P::ClearRecentProjects => {
                    prefs.recent.clear();
                    self.model.succeed("Cleared recent projects");
                }
                P::ResetPanelSizes => {
                    prefs.reset_layout();
                    self.model.succeed("Workspace panel sizes reset");
                }
                viewport => {
                    match viewport {
                        P::Projection(orthographic) => {
                            prefs.default_orthographic = Some(orthographic)
                        }
                        P::PreviewField => {
                            prefs.show_preview_field = Some(!prefs.show_preview_field())
                        }
                        P::SurfaceDetail => prefs.render_detail = Some(!prefs.render_detail()),
                        P::Reflections => {
                            prefs.render_reflections = Some(!prefs.render_reflections())
                        }
                        P::Shadows => prefs.render_shadows = Some(!prefs.render_shadows()),
                        P::FullCad => prefs.render_full_cad = Some(!prefs.render_full_cad()),
                        P::RenderStats => {
                            prefs.show_render_stats = Some(!prefs.show_render_stats())
                        }
                        P::ReopenProject | P::ClearRecentProjects | P::ResetPanelSizes => {
                            unreachable!()
                        }
                    }
                    self.model
                        .apply_viewport_prefs(matches!(viewport, P::Projection(_)));
                    self.mark_all_viewports_dirty();
                }
            }
            self.model.persist_preferences();
        }
    }
}
mod controller;
pub(crate) use commands::PreferenceCommand;
mod diagnostics;
mod graphics;
mod keybindings;
mod model;
mod mouse {
    //! Keep the shortcut guide in sync with the active mouse bindings.
    use super::{
        primitives::{section_block, setting_row, toggle_switch},
        *,
    };
    use crate::{
        app::mouse::{Chord, Motion, MousePreset},
        ui::KbdGroup,
    };

    impl Hub {
        pub(super) fn mouse_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
            let prefs = &self.model.prefs;
            let preset = prefs.mouse_preset;
            let highlighted = self.settings.highlighted_id;
            let choices = super::presets::preset_choices(
                "mouse-preset",
                &MousePreset::OPTIONS,
                preset,
                p,
                cx,
                |hub, next| {
                    hub.model.prefs.mouse_preset = next;
                },
            );
            let bindings = div().flex().flex_wrap().gap_x_5().gap_y_2().children(
                preset.bindings().iter().map(|&(motion, chord)| {
                    let action = match motion {
                        Motion::Orbit => "Orbit",
                        Motion::Pan => "Pan",
                        Motion::Zoom => "Zoom",
                    };
                    let keys = match chord {
                        Chord::Right => "Right drag",
                        Chord::CtrlRight => "Ctrl+Right drag",
                        Chord::Middle => "Middle drag",
                        Chord::ShiftMiddle => "Shift+Middle drag",
                        Chord::CtrlMiddle => "Ctrl+Middle drag",
                    };
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .text_size(ui_px(12.))
                        .text_color(p.muted)
                        .child(action)
                        .child(KbdGroup::from_shortcut(keys, p))
                }),
            );
            let guide = div()
                .py_2()
                .flex()
                .flex_col()
                .gap_3()
                .when(highlighted == Some("viewport-mouse"), |el| {
                    el.border_l_2().border_color(p.accent).pl_2()
                })
                .child(choices)
                .child(bindings);
            let wheel = setting_row(
                "Reverse wheel zoom",
                if prefs.reverse_wheel_zoom {
                    "Scroll down to zoom in. Pinch direction stays the same."
                } else {
                    "Scroll up to zoom in. Pinch direction stays the same."
                },
                highlighted == Some("viewport-wheel"),
                toggle_switch(
                    "reverse-wheel-zoom",
                    prefs.reverse_wheel_zoom,
                    true,
                    cx,
                    |hub, _, _| {
                        hub.model.prefs.reverse_wheel_zoom = !hub.model.prefs.reverse_wheel_zoom;
                        hub.model.persist_preferences();
                    },
                ),
                p,
            );
            section_block(
     "Mouse navigation",
     Some("Robot and Field share these controls. Double-click the middle button to fit the scene."),
     vec![guide.into_any_element(),wheel.into_any_element()],
     p,
     )
        }
    }
}
mod presets {
    //! Wrapping preset selector shared by controller and mouse settings.
    use gpui_base::A11yDisabledExt as _;

    use super::*;
    use crate::ui::interactive;

    pub(super) fn preset_choices<T: Copy + PartialEq + 'static>(
        id: &'static str,
        options: &[(T, &'static str)],
        current: T,
        p: Palette,
        cx: &Context<Hub>,
        apply: impl Fn(&mut Hub, T) + Copy + 'static,
    ) -> Div {
        div()
            .flex()
            .flex_wrap()
            .gap_1()
            .children(
                options
                    .iter()
                    .copied()
                    .enumerate()
                    .map(|(idx, (layout, name))| {
                        let selected = current == layout;
                        interactive(div().id((id, idx)), p)
                            .role(Role::Button)
                            .aria_label(name)
                            .aria_selected(selected)
                            .flex()
                            .items_center()
                            .justify_center()
                            .flex_grow(1.)
                            .h(ui_px(34.))
                            .px_2()
                            .rounded_md()
                            .text_size(ui_px(13.))
                            .font_weight(FontWeight::MEDIUM)
                            .when_else(
                                selected,
                                |el| el.bg(p.accent).text_color(p.on_action),
                                |el| {
                                    el.bg(p.raised)
                                        .text_color(p.muted)
                                        .hover(move |s| s.bg(p.border).text_color(p.text))
                                },
                            )
                            .child(name)
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                apply(hub, layout);
                                hub.model.persist_preferences();
                                cx.notify();
                            }))
                            .a11y_disabled(false)
                    }),
            )
    }
}
mod primitives;
mod sdk;
mod sections;
mod sidebar;
mod tools_sections;
mod world;

use gpui::{prelude::*, *};
use gpui_component::{
    input::{InputEvent, InputState},
    scroll::ScrollableElement as _,
};
pub(crate) use model::{SettingsSection, NAV_GROUPS};

use crate::{
    app::keybindings::{KeyCombo, ShortcutAction},
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{icons::icon_sized, Button},
};

#[derive(Default)]
pub(crate) struct SettingsUi {
    pub(crate) open: bool,
    pub(crate) section: SettingsSection,
    pub(crate) search_input: Option<Entity<InputState>>,
    pub(crate) active_result: usize,
    pub(crate) highlighted_id: Option<&'static str>,
    binding_focus: Option<[FocusHandle; 8]>,
    hovered_button: Option<crate::app::controller::PadButton>,
    pub(crate) editing_button: Option<crate::app::controller::PadButton>,
    pub(crate) capturing_shortcut: Option<ShortcutAction>,
    pub(crate) shortcut_conflict: Option<keybindings::KeybindingConflict>,
    checking_tools: bool,
    tool_report: Option<(std::path::PathBuf, String)>,
    mcp_port: Option<Entity<InputState>>,
    pub(crate) diag_search: Option<Entity<InputState>>,
    pub(crate) diag_level: diagnostics::DiagLevel,
}

impl Hub {
    pub(crate) fn open_settings(
        &mut self,
        section: SettingsSection,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.context_menu = None;
        self.settings.open = true;
        self.jump_to_setting(section, None, window, cx);
    }

    pub(crate) fn toggle_settings(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if self.settings.open {
            self.close_settings(window, cx);
        } else {
            self.open_settings(self.settings.section, window, cx);
        }
    }

    pub(crate) fn close_settings(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.settings.open = false;
        self.settings.highlighted_id = None;
        self.settings.hovered_button = None;
        self.settings.editing_button = None;
        self.settings.capturing_shortcut = None;
        self.settings.shortcut_conflict = None;
        self.appearance.dialog = None;
        self.clear_settings_search(window, cx);
        self.focus.focus(window, cx);
    }

    pub(crate) fn ensure_settings_search(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.settings.search_input {
            return input.clone();
        }
        let input = cx.new(|cx| InputState::new(window, cx).placeholder("Search"));
        cx.observe(&input, |hub, _, cx| {
            hub.settings.active_result = 0;
            cx.notify();
        })
        .detach();
        cx.subscribe_in(&input, window, |hub, _, event: &InputEvent, window, cx| {
            if matches!(event, InputEvent::PressEnter { .. }) {
                let query = hub.settings_search_query(cx);
                let results = model::search_settings(&query);
                if let Some(item) = results.get(hub.settings.active_result) {
                    hub.jump_to_setting(item.section, Some(item.id), window, cx);
                    cx.notify();
                }
            }
        })
        .detach();
        self.settings.search_input = Some(input.clone());
        input
    }

    pub(crate) fn focus_settings_search(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let input = self.ensure_settings_search(window, cx);
        input.focus_handle(cx).focus(window, cx);
    }

    pub(crate) fn clear_settings_search(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if let Some(input) = self.settings.search_input.clone() {
            input.update(cx, |state, cx| state.set_value(String::new(), window, cx));
        }
        self.settings.active_result = 0;
    }

    pub(crate) fn settings_search_query(&self, cx: &App) -> String {
        self.settings
            .search_input
            .as_ref()
            .map(|i| i.read(cx).value().to_string())
            .unwrap_or_default()
    }

    pub(crate) fn jump_to_setting(
        &mut self,
        section: SettingsSection,
        target_id: Option<&'static str>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.settings.section = section;
        self.settings.highlighted_id = target_id;
        self.settings.hovered_button = None;
        self.settings.editing_button = None;
        self.settings.capturing_shortcut = None;
        self.settings.shortcut_conflict = None;
        self.clear_settings_search(window, cx);
        if section == SettingsSection::Controller {
            self.focus_bindings(window, cx);
        } else {
            self.focus.focus(window, cx);
        }
    }

    /// Handles keyboard shortcuts while the Settings pop-out modal is open.
    /// Returns `true` if the event was consumed.
    pub(crate) fn handle_settings_key(
        &mut self,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if !self.settings.open {
            return false;
        }
        let k = &event.keystroke;

        // Keybinding capture mode intercepts all keystrokes before any other Settings shortcut.
        if let Some(action) = self.settings.capturing_shortcut {
            if k.key == "escape" {
                self.settings.capturing_shortcut = None;
                self.settings.shortcut_conflict = None;
                cx.notify();
                return true;
            }
            if event.is_held {
                return true;
            }
            if let Some(combo) = KeyCombo::from_keystroke(k) {
                self.settings.capturing_shortcut = None;
                let keys = &mut self.model.prefs.keybindings;
                if let Some(owner) = keys.conflict_for(action, &combo) {
                    self.settings.shortcut_conflict = Some(keybindings::KeybindingConflict {
                        action,
                        combo,
                        owner,
                    });
                } else {
                    self.settings.shortcut_conflict = None;
                    keys.reassign(action, combo);
                    self.model.persist_preferences();
                }
                cx.notify();
            }
            return true;
        }

        let query = self.settings_search_query(cx);
        let is_searching = !query.trim().is_empty();

        if k.key == "escape" {
            if self.appearance.dialog.is_some() {
                self.appearance.dialog = None;
                self.focus.focus(window, cx);
            } else if self.settings.editing_button.is_some() {
                self.settings.hovered_button = None;
                self.settings.editing_button = None;
            } else if self.settings.shortcut_conflict.is_some() {
                self.settings.shortcut_conflict = None;
            } else if is_searching {
                self.clear_settings_search(window, cx);
                self.focus.focus(window, cx);
            } else {
                self.close_settings(window, cx);
            }
            cx.notify();
            return true;
        }

        if self.appearance.dialog.is_some() {
            return false;
        }

        if self.try_handle_zoom_shortcut(event, window, cx, false) {
            return true;
        }

        if !event.is_held
            && self
                .model
                .prefs
                .keybindings
                .matches(ShortcutAction::OpenSettings, k)
        {
            self.close_settings(window, cx);
            cx.notify();
            return true;
        }

        let cmd = k.modifiers.control || k.modifiers.platform;
        if (cmd && k.key == "f" && !k.modifiers.shift && !k.modifiers.alt)
            || (!cmd
                && !k.modifiers.alt
                && k.key == "/"
                && self
                    .overlay_focus
                    .as_ref()
                    .is_some_and(|(_, focus)| focus.is_focused(window)))
        {
            self.focus_settings_search(window, cx);
            cx.notify();
            return true;
        }

        if is_searching {
            let results = model::search_settings(&query);
            if !results.is_empty() {
                match k.key.as_str() {
                    "down" => {
                        self.settings.active_result =
                            (self.settings.active_result + 1) % results.len();
                        cx.notify();
                        return true;
                    }
                    "up" => {
                        self.settings.active_result =
                            (self.settings.active_result + results.len() - 1) % results.len();
                        cx.notify();
                        return true;
                    }
                    "enter" => {
                        if let Some(item) = results.get(self.settings.active_result) {
                            self.jump_to_setting(item.section, Some(item.id), window, cx);
                            cx.notify();
                            return true;
                        }
                    }
                    _ => {}
                }
            }
        }

        false
    }

    /// Renders the floating Settings overlay modal (`AppRouteModal` + `_chat.settings.tsx`).
    pub(crate) fn settings_modal(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Option<Stateful<Div>> {
        if !self.settings.open {
            return None;
        }

        let vw = f32::from(w.viewport_size().width);
        let pad = if vw >= 1024.0 { 36.0 } else { 18.0 };
        let compact = vw / self.model.prefs.ui_scale() < 720.0;
        let section = self.settings.section;
        let can_restore = self.model.prefs.has_custom_device_defaults();
        let show_restore = section.shows_restore_defaults();

        let sidebar = self.render_settings_sidebar(p, w, cx);
        let body = match section {
            SettingsSection::General => self.render_general_settings(p, cx),
            SettingsSection::Appearance => self.appearance_settings_body(
                p,
                (vw - 2. * pad) / self.model.prefs.ui_scale() < 792.,
                w,
                cx,
            ),
            SettingsSection::Workspace => self.render_workspace_settings(p, w, cx),
            SettingsSection::Viewport => self.render_viewport_settings(p, cx),
            SettingsSection::Graphics => self.graphics_settings(p, cx),
            SettingsSection::Controller => {
                let width = ((vw - 2. * pad) / self.model.prefs.ui_scale()).min(1240.) - 2.;
                let pane = width - sidebar::width(w).min(width * 0.38);
                self.controller_settings(p, pane.min(960.) - if compact { 24. } else { 48. }, w, cx)
            }
            SettingsSection::Keybindings => self.render_keybindings_settings(p, cx),
            SettingsSection::Firmware => self.render_firmware_settings(p, cx),
            SettingsSection::Agent => self.render_agent_settings(p, w, cx),
            SettingsSection::About => self.render_about_settings(p, cx),
            SettingsSection::Diagnostics => self.render_diagnostics_settings(p, w, cx),
        };

        let breadcrumb = div()
            .flex()
            .items_center()
            .gap_2()
            .text_size(ui_px(13.))
            .when(!compact, |el| {
                el.child(div().text_color(p.dim).child("App Settings"))
                    .child(div().text_color(p.dimmer).child("/"))
            })
            .child(
                div()
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.text)
                    .child(section.label()),
            );

        let restore_btn = show_restore.then(|| {
            Button::Quiet
                .component("settings-restore-defaults", can_restore, p)
                .accessibility_label("Restore device defaults")
                .when(can_restore, |el| {
                    el.on_click(cx.listener(|hub, _, _, cx| {
                        hub.settings.capturing_shortcut = None;
                        hub.settings.shortcut_conflict = None;
                        hub.model.prefs.restore_device_defaults();
                        hub.model.apply_viewport_prefs(true);
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                        hub.model.succeed("Device defaults restored");
                        cx.notify();
                    }))
                })
                .child(icon_sized(
                    "rotate_ccw",
                    if can_restore { p.muted } else { p.dimmer },
                    13.,
                ))
                .when_else(
                    compact,
                    |el| el.tooltip("Restore device defaults"),
                    |el| el.child("Restore device defaults"),
                )
        });

        let close_btn = Button::Quiet
            .component("settings-close", true, p)
            .w(ui_px(32.))
            .px_0()
            .accessibility_label("Close")
            .tooltip("Close (Esc)")
            .child(icon_sized("close", p.muted, 14.))
            .on_click(cx.listener(|hub, _, w, cx| {
                hub.close_settings(w, cx);
                cx.notify();
            }));

        let header = div()
            .h(ui_px(48.))
            .flex_none()
            .border_b_1()
            .border_color(p.border)
            .pl_5()
            .pr_2p5()
            .flex()
            .items_center()
            .gap_3()
            .child(breadcrumb)
            // The footer already shows the section buttons. Keep the close
            // control visible when the header also has a restore action.
            .when(!compact && !show_restore, |el| {
                el.children(self.tab_prompts(p))
            })
            .child(div().flex_1())
            .children(restore_btn)
            .child(close_btn);

        let content_pane = div()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .flex()
            .flex_col()
            .rounded_r_lg()
            .bg(p.bg)
            .child(header)
            .child(
                div()
                    .overflow_y_scrollbar()
                    .id(("settings-body-scroll", section as usize))
                    .flex_1()
                    .min_h_0()
                    .child(
                        div()
                            .mx_auto()
                            .w_full()
                            .max_w(ui_px(if section == SettingsSection::Controller {
                                960.
                            } else {
                                840.
                            }))
                            .when_else(compact, |el| el.px_3(), |el| el.px_6())
                            .pt_6()
                            .pb_12()
                            .child(body),
                    ),
            );

        let popup = div()
            .id("settings-modal-popup")
            .w_full()
            .h_full()
            .max_w(ui_px(1240.))
            .max_h(ui_px(900.))
            .min_h_0()
            .min_w_0()
            .flex()
            .flex_row()
            .overflow_hidden()
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .bg(p.bg)
            .shadow_lg()
            .on_mouse_down(MouseButton::Left, |_, _, cx| {
                cx.stop_propagation();
            })
            .on_key_down(cx.listener(|hub, e: &KeyDownEvent, w, cx| {
                if hub.handle_settings_key(e, w, cx) {
                    cx.stop_propagation();
                }
            }))
            .child(sidebar)
            .child(content_pane);

        Some(
            div()
                .id("settings-modal-backdrop")
                .absolute()
                .inset_0()
                .p(px(pad))
                .bg(rgba(0x00000099))
                .flex()
                .items_center()
                .justify_center()
                .occlude()
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(|hub, _, w, cx| {
                        hub.close_settings(w, cx);
                        cx.notify();
                    }),
                )
                .child(popup),
        )
    }
}
