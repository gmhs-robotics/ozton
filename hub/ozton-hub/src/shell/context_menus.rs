//! Hub-specific right-click context menu builders backed by [`crate::ui::context_menu`].

use gpui::{Context, Div, Pixels, Point, Stateful, Window};

use super::{is_system_light, Hub, Menu, Page};
use crate::{
    clipboard,
    replay::DriverSide,
    theme::Palette,
    ui::context_menu::{ContextMenu, MenuItem as UiMenuItem},
    workspaces::{
        field::{
            brain_overlay::{self, BrainCorner, BrainDock},
            Data, Source, SplitMode,
        },
        settings::SettingsSection,
    },
};

pub(crate) type MenuItem = UiMenuItem<Hub>;

pub(crate) fn act(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    shortcut: Option<&'static str>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::action(label, glyph, shortcut, f)
}

pub(crate) fn toggle(
    label: impl Into<String>,
    active: bool,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::toggle(label, active, f)
}

fn danger(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::danger(label, glyph, f)
}

impl Hub {
    pub(crate) fn open_context_menu(
        &mut self,
        position: Point<Pixels>,
        items: Vec<MenuItem>,
        _w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.context_menu = Some(ContextMenu::new(position, items));
        cx.notify();
    }

    pub(crate) fn render_context_menu(
        &self,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        let menu = self.context_menu.as_ref()?;
        Some(menu.render(p, w, cx, |hub| hub.context_menu = None))
    }

    pub(crate) fn field_view_items(&self, id: u64) -> Vec<MenuItem> {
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
        items.push(UiMenuItem::Separator);
        items.extend(DriverSide::ALL.map(|side| {
            act(side.label(), None, None, move |hub, _, _| {
                hub.camera(id, |r, _, _| r.driver_view(side));
            })
        }));
        items
    }

    pub(crate) fn viewport_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            UiMenuItem::Header("CAMERA"),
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
            items.push(UiMenuItem::Separator);
            items.extend(self.field_view_items(id));
            items.push(UiMenuItem::Separator);
            items.push(UiMenuItem::Header("ROBOT & BRAIN"));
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
        items.push(UiMenuItem::Separator);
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

    pub(crate) fn brain_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            UiMenuItem::Header("V5 BRAIN"),
            act("Pop out window", Some("popout"), None, |hub, _, _| {
                hub.brain.dock = BrainDock::PopOut;
            }),
            act("Reset position", Some("refresh"), None, |hub, _, _| {
                hub.brain.dock_corner(BrainCorner::BottomLeft);
            }),
        ];
        items.push(UiMenuItem::Separator);
        items.push(UiMenuItem::Header("SNAP TO CORNER"));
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
        items.push(UiMenuItem::Separator);
        items.push(UiMenuItem::Header("PIXEL SCALE"));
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
        items.push(UiMenuItem::Separator);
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

    pub(crate) fn tab_menu_items(&self, id: u64) -> Vec<MenuItem> {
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
            UiMenuItem::Separator,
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
            UiMenuItem::Separator,
            danger("Close tab", Some("close"), move |hub, _, _| {
                hub.model.field.close(id);
            }),
        ]);
        items
    }

    pub(crate) fn transport_menu_items(&self, id: u64, duration: f64) -> Vec<MenuItem> {
        let mut items = vec![
            UiMenuItem::Header("PLAYBACK"),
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
        items.push(UiMenuItem::Separator);
        items.push(UiMenuItem::Header("SPEED"));
        let cur = self
            .model
            .field
            .tabs
            .iter()
            .find(|t| t.id == id)
            .map_or(1.0, |t| t.replay.speed);
        for rate in crate::replay::PLAYBACK_SPEEDS {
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
        items.push(UiMenuItem::Separator);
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

    pub(crate) fn global_menu_items(&self) -> Vec<MenuItem> {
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
            UiMenuItem::Separator,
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
            UiMenuItem::Separator,
            act("Settings", Some("gear"), Some("Ctrl+,"), |hub, w, cx| {
                hub.open_settings(SettingsSection::General, w, cx);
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
