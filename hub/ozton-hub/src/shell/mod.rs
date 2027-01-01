//! Native GPUI application lifecycle, main window shell, and global chrome.

mod agents;
pub(crate) mod command_palette;
pub(crate) mod commands;
mod companion;
pub(crate) mod context_menus;
mod controller;
pub(crate) mod deploy_bar;
pub(crate) mod detached;
pub(crate) mod device_bar;
pub(crate) mod dialogs;
mod driver;
mod feedback_ui;
pub(crate) mod header;
mod input;
mod jobs;
pub(crate) mod launch;
pub(crate) mod navigator;
pub(crate) mod new_project;
pub(crate) mod overlays;
pub(crate) mod pages;
pub(crate) mod popup_menus;
pub(crate) mod resize;
pub(crate) mod shortcuts;
pub(crate) mod titlebar;
#[cfg(any(target_os = "linux", target_os = "freebsd"))]
mod wayland_touch;
pub(crate) mod window_controls;

use std::{
    cell::Cell,
    collections::{HashMap, HashSet},
    path::PathBuf,
    rc::Rc,
    time::{Duration, Instant},
};

use gpui::{prelude::*, *};
use gpui_component::Root;
pub(crate) use input::Input;
pub(crate) use new_project::NewProject;
pub(crate) use pages::Page;

use crate::{
    render3d::Scenes,
    terminal::panel::TerminalView,
    theme::Palette,
    ui::{
        form::{Fields, Form},
        icons::{self, brand, icon},
        ContextMenu,
    },
    workspaces::{
        field::{brain_overlay, field_preview, rulebook, sessions, viewport, Source},
        runs::RunSort,
        settings::{appearance::AppearanceUi, SettingsUi},
    },
    App as Model,
};

pub(crate) struct Hub {
    native_picker_open: bool,
    driver: Option<driver::Fullscreen>,
    controller: controller::Navigation,
    pub(crate) context_menu: Option<ContextMenu>,
    pub(crate) brain: brain_overlay::BrainState,
    pub(crate) rules: rulebook::Reader,
    pub(crate) inspector_window_open: bool,
    pub(crate) detached_inspector_target: Option<u64>,
    pub(crate) inspector_preview: field_preview::FieldPreview,
    pub(crate) detached: HashSet<u64>,
    pub(crate) model: Model,
    pub(crate) fields: Fields,
    pub(crate) focus: FocusHandle,
    pub(crate) overlay_focus: Option<(&'static str, FocusHandle)>,
    input: Input,
    pub(crate) scenes: Scenes,
    pub(crate) views: HashMap<u64, viewport::Pane>,
    pub(crate) session_strip: sessions::SessionStrip,
    pub(crate) panels: resize::Panels,
    pub(crate) panel_drag: Option<resize::PanelDrag>,
    pub(crate) split_bounds: Rc<Cell<Bounds<Pixels>>>,
    pub(crate) terminal_view: TerminalView,
    pub(crate) appearance: AppearanceUi,
    pub(crate) settings: SettingsUi,
    palette: Option<Entity<gpui_component::command::CommandState>>,
    action_group: Option<command_palette::Group>,
    picker: Option<command_palette::files::Picker>,
    pub(crate) deploy_search: Option<Entity<gpui_component::input::InputState>>,
    pub(crate) runs_search: Option<Entity<gpui_component::input::InputState>>,
    pub(crate) runs_sort: RunSort,
    pub(crate) runs_confirm_cleanup: Vec<PathBuf>,
    pub(crate) runs_confirm_delete: Option<PathBuf>,
    jobs: jobs::JobBar,
    titlebar: titlebar::TitlebarState,
    pub(crate) last: Instant,
    pub(crate) last_palette: Option<Palette>,
    pub(crate) system_light: bool,
}

pub(crate) fn is_system_light(window: &Window) -> bool {
    matches!(
        window.appearance(),
        WindowAppearance::Light | WindowAppearance::VibrantLight
    )
}

pub(crate) fn run(ipc: ozton_workspace::instance::HubServer, paths: Vec<PathBuf>) {
    let prefs = crate::app::preferences::Preferences::load();
    #[cfg(any(target_os = "linux", target_os = "freebsd"))]
    {
        use gpui_renderer_wgpu::shared_texture::{DeviceOptions, DEVICE_OPTIONS};
        let _ = DEVICE_OPTIONS.set(DeviceOptions {
            prefer_discrete: prefs.graphics.prefer_discrete,
        });
    }
    let app = gpui_platform::application().with_assets(gpui_kit_assets::Assets);
    app.run(move |cx| {
        gpui_component::init(cx);
        crate::theme::init_fonts(cx);
        icons::init_fonts(cx);
        crate::theme::apply_fonts(cx);
        let bounds = Bounds::centered(None, size(px(1340.), px(840.)), cx);
        cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(640.), px(420.))),
                ..titlebar::main_window_options()
            },
            move |window, cx| {
                window.set_window_title("Ozton Hub");
                #[cfg(any(target_os = "linux", target_os = "freebsd"))]
                wayland_touch::start(window, cx);
                let hub = cx.new(|cx| {
                    let mut model = Model::new(prefs);
                    model.mcp_host = Some(
                        ozton_mcp::mcp::Host::start(model.prefs.mcp, &ipc).map_err(|error| {
                            crate::app::journal::event("ERROR", "mcp", error.to_string());
                            error.to_string()
                        }),
                    );
                    model.ipc = Some(ipc);
                    model.field.pending_recordings.extend(paths);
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
                                if hub.model.field.tabs.iter().any(|t| {
                                    t.replay.is_playing() || t.needs_live_frames() || t.is_loading()
                                }) || hub.views.values().any(|v| v.dirty || v.pending())
                                    || hub.has_view_transitions()
                                    || hub.jobs.active()
                                    || hub.controller.connected()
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
                    Hub::new(model, focus, window, cx)
                });
                let weak = hub.downgrade();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, Hub::request_window_close).unwrap_or(true)
                });
                cx.new(|cx| Root::new(hub, window, cx))
            },
        )
        .detach_and_log_err(cx);
        cx.activate(true);
    });
}

impl Hub {
    pub(crate) fn new(
        model: Model,
        focus: FocusHandle,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        Hub {
            model,
            context_menu: None,
            brain: brain_overlay::BrainState::default(),
            inspector_window_open: false,
            detached_inspector_target: None,
            inspector_preview: Default::default(),
            rules: Default::default(),
            native_picker_open: false,
            detached: HashSet::new(),
            fields: Fields::default(),
            focus,
            overlay_focus: None,
            input: Input::default(),
            scenes: Scenes::default(),
            views: HashMap::new(),
            session_strip: Default::default(),
            panels: Default::default(),
            panel_drag: None,
            split_bounds: Rc::new(Cell::new(Bounds::default())),
            terminal_view: TerminalView::default(),
            appearance: AppearanceUi::default(),
            settings: SettingsUi::default(),
            palette: None,
            action_group: None,
            picker: None,
            deploy_search: None,
            runs_search: None,
            runs_sort: RunSort::Newest,
            runs_confirm_cleanup: Vec::new(),
            runs_confirm_delete: None,
            driver: None,
            controller: Default::default(),
            jobs: Default::default(),
            titlebar: titlebar::TitlebarState::new(window, cx),
            last: Instant::now(),
            last_palette: None,
            system_light: is_system_light(window),
        }
    }

    fn handle_dropped_paths(
        &mut self,
        paths: &[PathBuf],
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if paths.is_empty() {
            return;
        }
        if !crate::app::commands::Action::OpenRecording.enabled(&self.model) {
            self.model
                .fail("Wait for the current recording job to finish before opening recordings");
            cx.notify();
            return;
        }
        let (accepted, rejected) = crate::workspaces::field::partition_recording_paths(paths);
        if self.model.loading_project() || self.model.transition.is_some() {
            self.model.field.pending_recordings.extend(accepted);
            if let Err(error) =
                crate::workspaces::field::format_batch_summary(0, rejected.len(), &rejected)
            {
                self.model.fail(error);
            }
        } else if self.model.open_recordings(accepted, rejected) > 0 && self.settings.open {
            self.close_settings(window, cx);
        }
        cx.notify();
    }

    fn request_window_close(&mut self, cx: &mut Context<Self>) -> bool {
        self.model.request_close();
        cx.notify();
        if self.model.exit {
            cx.quit();
        }
        self.model.exit
    }
}

impl Render for Hub {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let dt = self.last.elapsed().as_secs_f64();
        self.last = Instant::now();
        self.poll_agents(window, cx);
        self.poll_phone(window, cx);
        if !self.iphone_devices_open() {
            self.model.field.hide_pairing_code();
        }
        let m = &mut self.model;
        m.poll(dt);
        m.sync_ipc();
        m.poll_robot_sim_config();
        if m.sim_config.moving_joint() {
            window.request_animation_frame();
        }
        if m.sim_config.take_tie_request() {
            self.begin_addition(crate::workspaces::robot::Addition::String);
        }
        let m = &mut self.model;
        if m.field.companion_sync_status().1 && m.project.is_some() {
            m.prepare_preview();
        }
        m.field.publish(
            &m.preview_geometry,
            &mut self.scenes,
            m.prefs.effects(),
            m.project
                .as_ref()
                .map_or_else(Vec::new, |proj| proj.all_robot_tags()),
        );
        self.route_input(dt, window, cx);
        if self.model.page != Page::Recordings {
            self.runs_confirm_cleanup.clear();
            self.runs_confirm_delete = None;
        }
        let m = &mut self.model;
        if m.exit {
            cx.quit();
        }
        window.set_rem_size(crate::theme::ui_rem_size(m.prefs.ui_scale()));
        self.system_light = is_system_light(window);
        let p = m.prefs.resolve_palette(&mut m.themes, self.system_light);
        if self.last_palette != Some(p) {
            crate::theme::sync_gpui_theme(p, Some(window), cx);
            self.last_palette = Some(p);
        }

        self.sync_driver_view(window, cx);
        self.step_view_transitions(dt.min(0.1) as f32);
        self.sync_views(cx);
        self.drain_brain_images(cx);
        self.sync_brain_window(cx);
        let content = self.workspace(p, window, cx);
        self.sync_game_view(p, cx);
        if std::mem::take(&mut self.fields.changed) {
            for view in self.views.values_mut() {
                view.dirty = true;
            }
            cx.notify();
        }
        self.fields.finish();
        let toasts = self.render_toasts(p, cx);
        let ctx_menu = self.render_context_menu(window, cx);
        let panel_drag_target = self.panel_drag.as_ref().map(|d| d.target);
        div()
            .size_full()
            .relative()
            .flex()
            .flex_col()
            .bg(p.bg)
            .text_color(p.text)
            .font_family(crate::theme::ui_font())
            .text_size(crate::theme::ui_px(14.))
            .when_some(panel_drag_target, |el, target| {
                el.cursor(if target.is_horizontal_resize() {
                    CursorStyle::ResizeLeftRight
                } else {
                    CursorStyle::ResizeUpDown
                })
                .on_mouse_move(cx.listener(|hub, e: &MouseMoveEvent, w, cx| {
                    if e.dragging() {
                        if hub.handle_panel_drag_move(e.position, w.viewport_size()) {
                            cx.notify();
                        }
                    } else if hub.finish_panel_drag() {
                        cx.notify();
                    }
                }))
            })
            .track_focus(&self.focus)
            .capture_key_down(cx.listener(|hub, event, w, cx| {
                hub.desktop_input(input::InputSource::Keyboard);
                hub.capture_palette_key(event, w, cx);
            }))
            .capture_any_mouse_down(cx.listener(|hub, _, _, _| {
                hub.desktop_input(input::InputSource::Mouse);
            }))
            .on_drop::<ExternalPaths>(cx.listener(|hub, paths: &ExternalPaths, w, cx| {
                hub.handle_dropped_paths(paths.paths(), w, cx);
            }))
            .on_key_down(cx.listener(Self::key))
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|hub, e: &MouseDownEvent, w, cx| {
                    let items = hub.global_menu_items();
                    hub.open_context_menu(e.position, items, w, cx);
                }),
            )
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|hub, e, w, cx| {
                    if hub.finish_panel_drag() {
                        cx.notify();
                    }
                    hub.stop_brain_pointer_drag();
                    hub.release_pad(e, w, cx);
                }),
            )
            .on_mouse_up_out(
                MouseButton::Left,
                cx.listener(|hub, e, w, cx| {
                    if hub.finish_panel_drag() {
                        cx.notify();
                    }
                    hub.stop_brain_pointer_drag();
                    hub.release_pad(e, w, cx);
                }),
            )
            .child(div().relative().flex_1().min_h_0().child(content))
            .children(self.controller_hints(p, window))
            .children(toasts)
            .children(ctx_menu)
            .children(self.controller_overlay(p))
    }
}
