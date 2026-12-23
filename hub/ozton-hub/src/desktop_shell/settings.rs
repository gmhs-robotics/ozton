//! T3 Code-style pop-out Settings modal (ported from `AppRouteModal.tsx` and `_chat.settings.tsx`).
mod model;
mod primitives;
mod sections;
mod sidebar;
mod tools_sections;

use gpui::{prelude::*, *};
use gpui_component::input::{InputEvent, InputState};
pub(super) use model::SettingsSection;

use super::{icons::icon_sized, Hub};
use crate::theme::{ui_px, Palette};

#[derive(Default)]
pub(super) struct SettingsUi {
    pub(super) open: bool,
    pub(super) section: SettingsSection,
    pub(super) search_input: Option<Entity<InputState>>,
    pub(super) active_result: usize,
    pub(super) highlighted_id: Option<&'static str>,
}

impl Hub {
    pub(super) fn open_settings(
        &mut self,
        section: SettingsSection,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.menu = None;
        self.context_menu = None;
        self.settings.open = true;
        self.settings.section = section;
        self.settings.highlighted_id = None;
        self.clear_settings_search(window, cx);
        self.focus.focus(window, cx);
    }

    pub(super) fn toggle_settings(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if self.settings.open {
            self.close_settings(window, cx);
        } else {
            self.open_settings(self.settings.section, window, cx);
        }
    }

    pub(super) fn close_settings(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.settings.open = false;
        self.settings.highlighted_id = None;
        self.appearance.dialog = None;
        self.clear_settings_search(window, cx);
        self.focus.focus(window, cx);
    }

    pub(super) fn ensure_settings_search(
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

    pub(super) fn focus_settings_search(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let input = self.ensure_settings_search(window, cx);
        input.focus_handle(cx).focus(window, cx);
    }

    pub(super) fn clear_settings_search(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if let Some(input) = self.settings.search_input.clone() {
            input.update(cx, |state, cx| state.set_value(String::new(), window, cx));
        }
        self.settings.active_result = 0;
    }

    pub(super) fn settings_search_query(&self, cx: &App) -> String {
        self.settings
            .search_input
            .as_ref()
            .map(|i| i.read(cx).value().to_string())
            .unwrap_or_default()
    }

    pub(super) fn jump_to_setting(
        &mut self,
        section: SettingsSection,
        target_id: Option<&'static str>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.settings.section = section;
        self.settings.highlighted_id = target_id;
        self.clear_settings_search(window, cx);
        self.focus.focus(window, cx);
    }

    /// Handles keyboard shortcuts while the Settings pop-out modal is open.
    /// Returns `true` if the event was consumed.
    pub(super) fn handle_settings_key(
        &mut self,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if !self.settings.open {
            return false;
        }
        let k = &event.keystroke;
        let query = self.settings_search_query(cx);
        let is_searching = !query.trim().is_empty();

        if k.key == "escape" {
            if self.appearance.dialog.is_some() {
                self.appearance.dialog = None;
                self.focus.focus(window, cx);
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

        let cmd = k.modifiers.control || k.modifiers.platform;
        if cmd && k.key == "," && !event.is_held {
            self.close_settings(window, cx);
            cx.notify();
            return true;
        }
        if (cmd && k.key == "f" && !k.modifiers.shift && !k.modifiers.alt)
            || (!cmd && !k.modifiers.alt && k.key == "/" && self.focus.is_focused(window))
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
    pub(super) fn settings_modal(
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
            SettingsSection::Appearance => self.appearance_settings_body(p, cx),
            SettingsSection::Workspace => self.render_workspace_settings(p, cx),
            SettingsSection::Viewport => self.render_viewport_settings(p, cx),
            SettingsSection::Keybindings => self.render_keybindings_settings(p),
            SettingsSection::Firmware => self.render_firmware_settings(p, cx),
            SettingsSection::Companion => self.render_companion_settings(p, cx),
            SettingsSection::Agent => self.render_agent_settings(p, cx),
            SettingsSection::Storage => self.render_storage_settings(p, cx),
            SettingsSection::Diagnostics => self.render_diagnostics_settings(p, cx),
            SettingsSection::About => self.render_about_settings(p),
        };

        let breadcrumb = div()
            .flex()
            .items_center()
            .gap_2()
            .text_size(ui_px(13.))
            .when(!compact, |el| {
                el.child(div().text_color(p.dim).child("Settings"))
                    .child(div().text_color(p.dimmer).child("/"))
            })
            .child(
                div()
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.text)
                    .child(section.label()),
            );

        let restore_btn = show_restore.then(|| {
            div()
                .id("settings-restore-defaults")
                .flex()
                .flex_none()
                .items_center()
                .gap_1p5()
                .h(ui_px(28.))
                .px_2p5()
                .rounded_md()
                .text_size(ui_px(12.))
                .text_color(if can_restore { p.muted } else { p.dimmer })
                .when(!can_restore, |el| el.opacity(0.45))
                .when(can_restore, |el| {
                    el.cursor_pointer()
                        .hover(move |s| s.bg(p.raised).text_color(p.text))
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.model.prefs.restore_device_defaults();
                            hub.model.apply_viewport_prefs();
                            hub.mark_all_viewports_dirty();
                            hub.model
                                .deployment
                                .apply_defaults(Some(1), Some(false), Some(false));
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
                    |el| {
                        el.tooltip(|w, cx| {
                            gpui_component::tooltip::Tooltip::new("Restore device defaults")
                                .build(w, cx)
                        })
                    },
                    |el| el.child("Restore device defaults"),
                )
        });

        let close_btn = div()
            .id("settings-close")
            .size(ui_px(28.))
            .flex_none()
            .rounded_md()
            .flex()
            .items_center()
            .justify_center()
            .cursor_pointer()
            .hover(move |s| s.bg(p.raised))
            .tooltip(|w, cx| gpui_component::tooltip::Tooltip::new("Close (Esc)").build(w, cx))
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
            .child(div().flex_1())
            .children(restore_btn)
            .child(close_btn);

        let content_pane = div()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .flex()
            .flex_col()
            .bg(p.bg)
            .child(header)
            .child(
                div()
                    .id(("settings-body-scroll", section as usize))
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .child(
                        div()
                            .mx_auto()
                            .w_full()
                            .max_w(ui_px(840.))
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
            .rounded(ui_px(16.))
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
