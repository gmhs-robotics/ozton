//! GPUI Kit command palette with Ozton command metadata.
use gpui::{prelude::*, *};
use gpui_component::{
    command::{Command as KitCommand, CommandGroup, CommandItem, CommandState},
    Disableable as _,
};

use super::{commands::Command, icons::icon, Hub};
use crate::theme::{ui_px, Palette};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Group {
    Navigate,
    Firmware,
    Project,
    Recordings,
    Appearance,
    Robot,
    Settings,
    Viewport,
    Behaviors,
    Devices,
    Terminal,
}

impl Group {
    fn label(self) -> &'static str {
        match self {
            Self::Navigate => "Navigate",
            Self::Firmware => "Firmware & Brain",
            Self::Project => "Project & workspace",
            Self::Recordings => "Recordings",
            Self::Appearance => "Appearance",
            Self::Robot => "Robot",
            Self::Settings => "Settings",
            Self::Viewport => "Viewport",
            Self::Behaviors => "Behaviors",
            Self::Devices => "Devices",
            Self::Terminal => "Terminal",
        }
    }
}

struct PaletteItem {
    group: Group,
    glyph: &'static str,
    title: String,
    subtitle: Option<String>,
    command: Command,
}

mod browse;
mod catalog;
pub(super) mod files;
mod results;
use catalog::catalog;

impl Hub {
    pub(super) fn command_palette(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        if self.picker.is_none()
            && self.palette.is_none()
            && self.action_group.is_none()
            && self.using_gamepad()
        {
            self.action_group = Some(self.default_action_group());
        }
        let state = self
            .palette
            .get_or_insert_with(|| {
                let state = cx.new(|cx| CommandState::new(window, cx));
                state.update(cx, |state, cx| state.focus(window, cx));
                state
            })
            .clone();
        let query = state.read(cx).query(cx);
        let trimmed = query.trim_start();
        let actions_only = trimmed.starts_with('>');
        let filter = trimmed
            .strip_prefix('>')
            .unwrap_or(trimmed)
            .trim()
            .to_lowercase();
        let browsing = self.picker.is_none() && trimmed.is_empty();
        let selected = self.action_group.filter(|_| browsing);
        let owner = cx.weak_entity();
        let confirm_owner = owner.clone();
        let cancel_owner = owner.clone();
        let height = f32::from(window.viewport_size().height) / self.model.prefs.ui_scale();
        let top = (height * 0.08).min(72.);
        let reserved = if browsing { 166. } else { 112. };
        let palette = KitCommand::new(&state)
            .filterable(false)
            .placeholder("Search commands, or type > for actions…")
            .aria_label("Quick Actions")
            .on_cancel(move |window, cx| {
                cancel_owner
                    .update(cx, |hub, cx| {
                        hub.close_palette(window, cx);
                        cx.notify();
                    })
                    .ok();
            })
            .max_h(ui_px((height - top - reserved).clamp(48., 390.)))
            .on_query(move |_, _, cx| {
                owner.update(cx, |_, cx| cx.notify()).ok();
            });
        let palette = if let Some(picker) = &self.picker {
            picker.file_actions(palette, cx)
        } else {
            let (palette, commands) =
                self.action_results(palette, selected, &filter, actions_only, p);
            palette.on_confirm(move |index, window, cx| {
                let Some(command) = commands
                    .get(index.section)
                    .and_then(|group| group.get(index.row))
                    .cloned()
                else {
                    return;
                };
                confirm_owner
                    .update(cx, |hub, cx| {
                        if hub.model.palette_open && command.enabled(hub) {
                            hub.close_palette(window, cx);
                            if hub.settings.open
                                && !matches!(
                                    command,
                                    Command::Preference(_)
                                        | Command::OpenSettings(_)
                                        | Command::ToggleSettings
                                        | Command::SetColorScheme(_)
                                        | Command::ZoomIn
                                        | Command::ZoomOut
                                        | Command::ResetScale
                                )
                            {
                                hub.close_settings(window, cx);
                            }
                            hub.dispatch(command, window, cx);
                        }
                    })
                    .ok();
            })
        };

        div()
            .absolute()
            .inset_0()
            .bg(rgba(0x00000066))
            .flex()
            .justify_center()
            .items_start()
            .pt(ui_px(top))
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|hub, _, window, cx| {
                    hub.close_palette(window, cx);
                    cx.notify();
                }),
            )
            .child(
                div()
                    .w(ui_px(620.))
                    .max_w_full()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .rounded_lg()
                    .shadow_lg()
                    .overflow_hidden()
                    .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                    .when(browsing, |el| el.child(self.group_bar(p, cx)))
                    .child(palette),
            )
    }

    fn close_palette(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.model.palette_open = false;
        self.palette = None;
        self.action_group = None;
        self.picker = None;
        self.focus.focus(window, cx);
    }
}
