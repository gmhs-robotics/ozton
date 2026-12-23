//! Native GPUI application lifecycle and workspace routing.
mod brain_overlay;
mod commands;
mod context_menu;
mod detached;
mod dialogs;
pub(crate) mod form;
mod gestures;
mod header;
mod icons;
mod inspector_window;
mod launch;
mod markers;
mod navigator;
mod pages;
mod scoreboard;
mod sessions;
mod shortcuts;
mod toolbar;
mod transport;
mod viewport;
use icons::{brand, icon};
pub(crate) use pages::Page;
pub(crate) use shortcuts::Keys;
#[derive(Copy, Clone, PartialEq, Eq)]
enum Menu {
    Project,
    Source,
    Layout,
    Navigation,
    Phone,
    Diagnostics,
}

use std::{
    collections::{HashMap, HashSet},
    path::PathBuf,
    time::{Duration, Instant},
};

use form::Fields;
use gpui::{prelude::*, *};
use gpui_component::Root;

use crate::{
    desktop_field::{Data, Source},
    render3d::{Scenes, Viewport},
    theme::Palette,
    App as Model, Form,
};
struct Hub {
    menu: Option<Menu>,
    context_menu: Option<context_menu::ContextMenu>,
    brain: brain_overlay::BrainState,
    inspector_window_open: bool,
    detached: HashSet<u64>,
    model: Model,
    fields: Fields,
    focus: FocusHandle,
    keys: Keys,
    scenes: Scenes,
    views: HashMap<u64, viewport::Pane>,
    last: Instant,
}
pub(crate) fn run() {
    gpui_platform::application().run(|cx| {
        gpui_component::init(cx);
        crate::theme::init_fonts(cx);
        crate::theme::apply_fonts(cx);
        let bounds = Bounds::centered(None, size(px(1340.), px(840.)), cx);
        cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(640.), px(420.))),
                ..Default::default()
            },
            |window, cx| {
                window.set_window_title("Ozton Hub");
                let hub = cx.new(|cx| {
                    let mut model = Model::new();
                    model
                        .field
                        .pending_recordings
                        .extend(std::env::args_os().skip(1).map(PathBuf::from));
                    let focus = cx.focus_handle();
                    focus.focus(window, cx);
                    cx.spawn(async move |hub, cx| {
                        let mut interval = 16;
                        loop {
                            cx.background_executor()
                                .timer(Duration::from_millis(interval))
                                .await;
                            let Ok(next) = hub.update(cx, |hub: &mut Hub, cx| {
                                cx.notify();
                                if hub
                                    .model
                                    .field
                                    .tabs
                                    .iter()
                                    .any(|t| t.replay.is_playing() || t.source.streaming())
                                    || hub.views.values().any(|v| v.dirty || v.pending())
                                {
                                    16
                                } else {
                                    100
                                }
                            }) else {
                                break;
                            };
                            interval = next;
                        }
                    })
                    .detach();
                    Hub {
                        model,
                        menu: None,
                        context_menu: None,
                        brain: brain_overlay::BrainState::default(),
                        inspector_window_open: false,
                        detached: HashSet::new(),
                        fields: Fields::default(),
                        focus,
                        keys: Keys::default(),
                        scenes: Scenes::default(),
                        views: HashMap::new(),
                        last: Instant::now(),
                    }
                });
                let weak = hub.downgrade();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.model.request_close();
                        cx.notify();
                        if hub.model.exit {
                            cx.quit();
                        }
                        hub.model.exit
                    })
                    .unwrap_or(true)
                });
                cx.new(|cx| Root::new(hub, window, cx))
            },
        )
        .detach_and_log_err(cx);
        cx.activate(true);
    });
}
impl Render for Hub {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let dt = self.last.elapsed().as_secs_f64();
        self.last = Instant::now();
        self.keys.active = window.is_window_active();
        self.keys.modifiers = window.modifiers();
        self.keys.typing = !(self.focus.is_focused(window) || self.viewport_focused(window));
        if !self.keys.active || self.keys.typing {
            self.keys.pressed.clear();
            self.fields.held = None;
        }
        let m = &mut self.model;
        m.poll(dt);
        m.sync_ipc();
        m.poll_robot_sim_config();
        m.field
            .publish(m.project.as_ref().and_then(|proj| proj.robot_tag));
        if self.menu.is_some() {
            self.keys.active = false;
            self.keys.pressed.clear();
            self.fields.held = None;
        }
        m.update_sim_input(&self.keys);
        if m.exit {
            cx.quit();
        }
        let scale = m.prefs.ui_scale();
        window.set_rem_size(px(16. * scale));
        if gpui_component::Theme::global(cx).is_dark() == m.prefs.light {
            gpui_component::Theme::change(
                if m.prefs.light {
                    gpui_component::ThemeMode::Light
                } else {
                    gpui_component::ThemeMode::Dark
                },
                Some(window),
                cx,
            );
            crate::theme::apply_fonts(cx);
        }
        let p = Palette::new(m.prefs.light, m.prefs.accent);

        self.sync_views(cx);
        self.sync_brain_window(cx);
        let content = self.workspace(p, window, cx);
        if std::mem::take(&mut self.fields.changed) {
            for view in self.views.values_mut() {
                view.dirty = true;
            }
            cx.notify();
        }
        self.fields.finish(cx);
        let ctx_menu = self.render_context_menu(p, window, cx);
        div()
            .size_full()
            .relative()
            .flex()
            .flex_col()
            .bg(p.bg)
            .text_color(p.text)
            .font_family(crate::theme::ui_font())
            .text_size(px(13. * scale))
            .track_focus(&self.focus)
            .on_key_down(cx.listener(Self::key))
            .on_key_up(cx.listener(|hub, e: &KeyUpEvent, _, _| {
                hub.keys.pressed.remove(&e.keystroke.key);
                hub.keys.modifiers = e.keystroke.modifiers;
            }))
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|hub, e: &MouseDownEvent, w, cx| {
                    let items = hub.global_menu_items();
                    hub.open_context_menu(e.position, items, w, cx);
                }),
            )
            .on_mouse_up(MouseButton::Left, cx.listener(Self::release_pad))
            .on_mouse_up_out(MouseButton::Left, cx.listener(Self::release_pad))
            .child(content)
            .children(ctx_menu)
    }
}
