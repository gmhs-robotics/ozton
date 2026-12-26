//! Reusable right-click context menus across all regions of Ozton Hub.
use std::rc::Rc;

use super::{
    brain_overlay::{BrainCorner, BrainDock},
    *,
};
use crate::{clipboard, desktop_field::SplitMode, desktop_replay::DriverSide, theme, theme::ui_px};

type MenuAction = Rc<dyn Fn(&mut Hub, &mut Window, &mut Context<Hub>)>;

pub(super) enum MenuItem {
    Header(&'static str),
    Separator,
    Action {
        label: String,
        glyph: Option<&'static str>,
        shortcut: Option<&'static str>,
        active: bool,
        enabled: bool,
        danger: bool,
        run: MenuAction,
    },
}

impl MenuItem {
    pub(super) fn enabled(mut self, value: bool) -> Self {
        if let Self::Action { enabled, .. } = &mut self {
            *enabled = value;
        }
        self
    }
}

pub(super) struct ContextMenu {
    pub position: Point<Pixels>,
    pub items: Vec<MenuItem>,
}

pub(super) fn act(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    shortcut: Option<&'static str>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    MenuItem::Action {
        label: label.into(),
        glyph,
        shortcut,
        active: false,
        enabled: true,
        danger: false,
        run: Rc::new(f),
    }
}

pub(super) fn toggle(
    label: impl Into<String>,
    active: bool,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    MenuItem::Action {
        label: label.into(),
        glyph: if active { Some("check") } else { None },
        shortcut: None,
        active,
        enabled: true,
        danger: false,
        run: Rc::new(f),
    }
}

fn danger(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    MenuItem::Action {
        label: label.into(),
        glyph,
        shortcut: None,
        active: false,
        enabled: true,
        danger: true,
        run: Rc::new(f),
    }
}

impl Hub {
    pub(super) fn open_context_menu(
        &mut self,
        position: Point<Pixels>,
        items: Vec<MenuItem>,
        _w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.context_menu = Some(ContextMenu { position, items });
        cx.notify();
    }

    pub(super) fn render_context_menu(
        &self,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        let menu = self.context_menu.as_ref()?;
        let width = 228.0_f32;
        let est_height = menu.items.iter().fold(12.0_f32, |acc, item| {
            acc + match item {
                MenuItem::Separator => 9.0,
                MenuItem::Header(_) => 22.0,
                MenuItem::Action { .. } => 28.0,
            }
        });
        let vp = w.viewport_size();
        let rem_size = w.rem_size();
        let available_width = (vp.width - px(16.)).max(px(0.));
        let available_height = (vp.height - px(16.)).max(px(0.));
        let menu_width = ui_px(width).to_pixels(rem_size).min(available_width);
        let menu_height = ui_px(est_height).to_pixels(rem_size).min(available_height);
        let max_x = f32::from(available_width - menu_width + px(8.));
        let max_y = f32::from(available_height - menu_height + px(8.));
        let x = f32::from(menu.position.x).clamp(8.0, max_x);
        let y = f32::from(menu.position.y).clamp(8.0, max_y);

        let mut list = div()
            .id("context-menu-list")
            .flex()
            .flex_col()
            .w(menu_width)
            .max_h(available_height)
            .overflow_y_scroll()
            .py_1()
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .bg(p.raised)
            .shadow_lg()
            .font_family(theme::ui_font())
            .text_size(ui_px(12.))
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|_, _, _, cx| cx.stop_propagation()),
            )
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|_, _, _, cx| cx.stop_propagation()),
            );

        for (idx, item) in menu.items.iter().enumerate() {
            match item {
                MenuItem::Separator => {
                    list = list.child(div().flex_none().h_px().my_1().mx_2().bg(p.border));
                }
                MenuItem::Header(title) => {
                    list = list.child(
                        div()
                            .flex_none()
                            .px_3()
                            .pt_1()
                            .pb_0p5()
                            .text_size(ui_px(10.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child(*title),
                    );
                }
                MenuItem::Action {
                    label,
                    glyph,
                    shortcut,
                    active,
                    enabled,
                    danger,
                    run,
                } => {
                    let fg = if !enabled {
                        p.dim
                    } else if *danger {
                        p.danger
                    } else if *active {
                        p.accent
                    } else {
                        p.text
                    };
                    let icon_col = if *danger {
                        p.danger
                    } else if *active {
                        p.accent
                    } else {
                        p.muted
                    };
                    let action = run.clone();
                    let row = div()
                        .id(("ctx-item", idx))
                        .flex()
                        .flex_none()
                        .items_center()
                        .justify_between()
                        .h(ui_px(28.))
                        .mx_1()
                        .px_2()
                        .rounded_md()
                        .text_color(fg)
                        .when(*enabled, |el| {
                            el.cursor_pointer()
                                .hover(move |s| s.bg(p.panel))
                                .on_click(cx.listener(move |hub, _, w, cx| {
                                    hub.context_menu = None;
                                    action(hub, w, cx);
                                    cx.notify();
                                }))
                        })
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .min_w_0()
                                .child(
                                    div()
                                        .w(ui_px(16.))
                                        .flex()
                                        .items_center()
                                        .justify_center()
                                        .children(glyph.map(|g| icon(g, icon_col))),
                                )
                                .child(div().truncate().child(label.clone())),
                        )
                        .children(shortcut.map(|s| {
                            div()
                                .font_family(theme::mono_font())
                                .text_size(ui_px(10.))
                                .text_color(p.dim)
                                .child(s)
                        }));
                    list = list.child(row);
                }
            }
        }

        Some(
            div()
                .id("ctx-backdrop")
                .absolute()
                .inset_0()
                .occlude()
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(|hub, _, _, cx| {
                        hub.context_menu = None;
                        cx.notify();
                    }),
                )
                .on_mouse_down(
                    MouseButton::Right,
                    cx.listener(|hub, _, _, cx| {
                        hub.context_menu = None;
                        cx.notify();
                    }),
                )
                .child(div().absolute().left(px(x)).top(px(y)).child(list)),
        )
    }

    pub(super) fn field_view_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            act("Field overview", None, None, move |hub, _, _| {
                hub.camera(id, |r, _, _| r.field_overview());
            }),
            act("Top-down view", None, None, move |hub, _, _| {
                hub.camera(id, |r, _, _| {
                    r.field_overview();
                    r.top = true;
                });
            }),
        ];
        if let Some(tab) = self.model.field.tabs.iter().find(|tab| tab.id == id) {
            if matches!(tab.source, Source::Simulation(_)) && tab.has_route_history() {
                items.push(act(
                    "Export to Blender…",
                    Some("export"),
                    None,
                    move |hub, _, _| hub.model.export_blender(id),
                ));
            }
            if !matches!(&tab.source, Source::Camera(_)) {
                items.push(toggle(
                    "Follow robot",
                    tab.replay.follow,
                    move |hub, _, _| {
                        hub.camera(id, |r, _, _| r.toggle_robot_follow());
                    },
                ));
            }
        }
        items.push(MenuItem::Separator);
        items.extend(DriverSide::ALL.map(|side| {
            act(side.label(), None, None, move |hub, _, _| {
                hub.camera(id, |r, _, _| r.driver_view(side));
            })
        }));
        items
    }

    pub(super) fn viewport_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            MenuItem::Header("CAMERA"),
            act("Fit view", Some("corner"), Some("F"), move |hub, _, _| {
                hub.camera(id, |r, _, _| r.fit_view());
            }),
            act(
                "Reset camera",
                Some("refresh"),
                Some("Home"),
                move |hub, _, _| {
                    hub.camera(id, |r, _, _| r.reset_camera());
                },
            ),
        ];
        if id == 0 {
            items.extend([
                act("Top-down view", None, None, move |hub, _, _| {
                    hub.camera(id, |r, _, _| r.top = true);
                }),
                act("3D Orbit view", None, None, move |hub, _, _| {
                    hub.camera(id, |r, _, _| r.top = false);
                }),
            ]);
        } else {
            items.push(MenuItem::Separator);
            items.extend(self.field_view_items(id));
            items.push(MenuItem::Separator);
            items.push(MenuItem::Header("ROBOT & BRAIN"));
            items.push(act(
                "Inspect robot state…",
                Some("info"),
                None,
                |hub, _, cx| {
                    hub.open_tech_inspector(cx);
                },
            ));
            if let Some(tab) = self.model.field.tabs.iter().find(|t| t.id == id) {
                if brain_overlay::tab_has_sim_brain(tab) {
                    let hidden = self.brain.is_hidden(id);
                    items.push(act(
                        if self.brain.dock == BrainDock::PopOut {
                            "Dock V5 Brain to corner"
                        } else {
                            "Pop out V5 Brain…"
                        },
                        Some("popout"),
                        None,
                        move |hub, _, _| {
                            hub.brain.set_hidden(id, false);
                            if hub.brain.dock == BrainDock::PopOut {
                                hub.brain.dock_overlay();
                            } else {
                                hub.brain.dock = BrainDock::PopOut;
                            }
                        },
                    ));
                    items.push(toggle(
                        "Show V5 Brain overlay",
                        self.brain.dock == BrainDock::Corner && !hidden,
                        move |hub, _, _| {
                            if hub.brain.is_hidden(id) {
                                hub.brain.set_hidden(id, false);
                                hub.brain.dock_overlay();
                            } else {
                                hub.brain.set_hidden(id, true);
                            }
                        },
                    ));
                }
            }
            if let Some(tab) = self.model.field.tabs.iter().find(|t| t.id == id) {
                if let Some(Data::Telemetry(d)) = &tab.data {
                    if let Some(s) = &d.session {
                        let pose = crate::sim_events::sim_truth_at(s, tab.replay.t)
                            .map(|tr| (tr.pose.x, tr.pose.y, tr.pose.heading))
                            .or_else(|| {
                                crate::scene::estimate_at(s, tab.replay.t)
                                    .map(|pos| (pos.x, pos.y, pos.h))
                            });
                        if let Some((x, y, h)) = pose {
                            items.push(act("Copy pose", Some("copy"), None, move |hub, _, _| {
                                let text = format!(
                                    "x={:.1} in, y={:.1} in, heading={:.1} deg",
                                    x * 39.3701,
                                    y * 39.3701,
                                    h.to_degrees()
                                );
                                clipboard::set_text(&text);
                                hub.model.feedback.success("Copied pose".into());
                            }));
                        }
                    }
                }
            }
        }
        items.push(MenuItem::Separator);
        items.push(act(
            "Quick Actions…",
            Some("search"),
            Some("F1"),
            |hub, _, _| {
                hub.model.open_quick_actions();
            },
        ));
        items
    }

    pub(super) fn brain_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            MenuItem::Header("V5 BRAIN"),
            act("Pop out window", Some("popout"), None, |hub, _, _| {
                hub.brain.dock = BrainDock::PopOut;
            }),
            act("Reset position", Some("refresh"), None, |hub, _, _| {
                hub.brain.dock_corner(BrainCorner::BottomLeft);
            }),
        ];
        items.push(MenuItem::Separator);
        items.push(MenuItem::Header("SNAP TO CORNER"));
        for corner in BrainCorner::ALL {
            items.push(toggle(
                corner.label(),
                self.brain.dock == BrainDock::Corner
                    && self.brain.position.is_none()
                    && self.brain.corner == corner,
                move |hub, _, _| {
                    hub.brain.dock_corner(corner);
                },
            ));
        }
        items.push(MenuItem::Separator);
        items.push(MenuItem::Header("PIXEL SCALE"));
        let active_scale = self.brain.effective_scale(self.brain.last_display_scale);
        for k in 1..=4u32 {
            items.push(toggle(
                format!("{k}× ({}×{})", 480 * k, 272 * k),
                active_scale == k,
                move |hub, _, _| {
                    hub.brain.set_scale(k);
                },
            ));
        }
        items.push(MenuItem::Separator);
        items.push(act(
            "Hide V5 Brain",
            Some("close"),
            None,
            move |hub, _, _| {
                hub.brain.set_hidden(id, true);
            },
        ));
        items
    }

    pub(super) fn tab_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let can_dup = self
            .model
            .field
            .tabs
            .iter()
            .any(|t| t.id == id && matches!(t.source, Source::Replay { .. }));
        let mut items = vec![
            act("Focus", Some("eye"), None, move |hub, _, _| {
                hub.model.page = Page::Field;
                hub.model.field.focus(id);
            }),
            act(
                "Inspect robot state…",
                Some("info"),
                None,
                move |hub, _, cx| {
                    hub.model.field.focus(id);
                    hub.open_tech_inspector(cx);
                },
            ),
        ];
        if can_dup {
            items.push(act(
                "Open second view",
                Some("split"),
                None,
                move |hub, _, _| {
                    hub.model.field.new_view_of(id);
                },
            ));
        }
        items.extend([
            MenuItem::Separator,
            act("Split right", Some("split"), None, move |hub, _, _| {
                hub.model.field.focus(id);
                hub.model.field.set_split(SplitMode::SplitRight);
            }),
            act("Split below", Some("split"), None, move |hub, _, _| {
                hub.model.field.focus(id);
                hub.model.field.set_split(SplitMode::SplitBelow);
            }),
            act("Detach window", Some("popout"), None, move |hub, _, _| {
                if let Some(tab) = hub.model.field.tab_mut(id) {
                    tab.detached = true;
                }
            }),
            MenuItem::Separator,
            danger("Close tab", Some("close"), move |hub, _, _| {
                hub.model.field.close(id);
            }),
        ]);
        items
    }

    pub(super) fn transport_menu_items(&self, id: u64, duration: f64) -> Vec<MenuItem> {
        let mut items = vec![
            MenuItem::Header("PLAYBACK"),
            act(
                "Play / Pause",
                Some("play"),
                Some("Space"),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.transport(duration);
                    }
                },
            ),
            act(
                "Jump to start",
                Some("rewind"),
                Some("0"),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.seek(0.);
                    }
                },
            ),
        ];
        items.push(MenuItem::Separator);
        items.push(MenuItem::Header("SPEED"));
        let cur = self
            .model
            .field
            .tabs
            .iter()
            .find(|t| t.id == id)
            .map_or(1.0, |t| t.replay.speed);
        for rate in crate::desktop_replay::PLAYBACK_SPEEDS {
            items.push(toggle(
                format!("{rate}×"),
                (cur - rate).abs() < 0.01,
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        *r.rate() = rate;
                    }
                },
            ));
        }
        items.push(MenuItem::Separator);
        items.push(act(
            "Inspect robot state…",
            Some("info"),
            None,
            |hub, _, cx| {
                hub.open_tech_inspector(cx);
            },
        ));
        items
    }

    pub(super) fn global_menu_items(&self) -> Vec<MenuItem> {
        let mut items = vec![
            act(
                "Quick Actions…",
                Some("search"),
                Some("F1"),
                |hub, _, _| {
                    hub.model.open_quick_actions();
                },
            ),
            act("Add source…", Some("plus"), None, |hub, w, cx| {
                hub.open_context_menu(w.mouse_position(), hub.source_menu_items(), w, cx);
            }),
            act(
                "Inspect robot state…",
                Some("info"),
                None,
                |hub, _, cx| {
                    hub.open_tech_inspector(cx);
                },
            ),
            MenuItem::Separator,
            toggle(
                "Show Inspector",
                self.panels.inspector_visible,
                |hub, _, _| {
                    hub.toggle_inspector();
                },
            ),
            toggle("Show Terminal", self.model.terminal.open, |hub, _, _| {
                hub.model.terminal.toggle();
            }),
            toggle(
                "Light theme",
                self.last_palette.is_some_and(|p| p.is_light),
                |hub, w, _| {
                    hub.model
                        .prefs
                        .toggle_light_dark(&mut hub.model.themes, is_system_light(w));
                    hub.model.persist_preferences();
                },
            ),
            MenuItem::Separator,
            act("Settings", Some("gear"), Some("Ctrl+,"), |hub, w, cx| {
                hub.open_settings(settings::SettingsSection::General, w, cx);
            }),
        ];
        if self.model.page == Page::Field {
            items.insert(
                3,
                act("Diagnostics", Some("pulse"), None, |hub, _, _| {
                    hub.menu = Some(Menu::Diagnostics);
                }),
            );
        }
        items
    }
}
