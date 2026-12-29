//! A detached view observes the same session and clock as the primary window.
use super::{commands::Command, *};
use crate::{app::keybindings::ShortcutAction, theme::ui_px};

struct Detached {
    owner: WeakEntity<Hub>,
    id: u64,
    focus: FocusHandle,
}
impl Render for Detached {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let id = self.id;
        let focus = self.focus.clone();
        let body = self
            .owner
            .update(cx, |hub, cx| {
                w.set_rem_size(crate::theme::ui_rem_size(hub.model.prefs.ui_scale()));
                if !hub
                    .model
                    .field
                    .tabs
                    .iter()
                    .any(|t| t.id == id && t.detached)
                {
                    hub.detached.remove(&id);
                    w.remove_window();
                    return None;
                }
                let p = hub
                    .model
                    .prefs
                    .resolve_palette(&mut hub.model.themes, is_system_light(w));

                Some(
                    div()
                        .size_full()
                        .relative()
                        .flex()
                        .flex_col()
                        .bg(p.bg)
                        .text_color(p.text)
                        .font_family(crate::theme::ui_font())
                        .text_size(ui_px(14.))
                        .child(hub.sessions(
                            Some(id),
                            f32::from(w.viewport_size().width) / hub.model.prefs.ui_scale(),
                            p,
                            cx,
                        ))
                        .child(hub.pane(id, p, w, cx))
                        .children(hub.render_context_menu(w, cx)),
                )
            })
            .unwrap_or_else(|_| {
                w.remove_window();
                None
            });
        let Some(body) = body else {
            return div();
        };
        body.track_focus(&focus).on_key_down(cx.listener(
            move |detached, e: &KeyDownEvent, window, cx| {
                if let Ok(handled) = detached.owner.update(cx, |hub, cx| {
                    let keys = &hub.model.prefs.keybindings;
                    if !e.is_held && keys.matches(ShortcutAction::CloseTabOrProject, &e.keystroke) {
                        hub.dispatch(Command::CloseTab(id), window, cx)
                    } else if !e.is_held && keys.matches(ShortcutAction::InspectRobot, &e.keystroke)
                    {
                        hub.dispatch(Command::InspectRobot(Some(id)), window, cx)
                    } else if hub.handle_replay_key(id, e, window, cx) {
                        true
                    } else if e.keystroke.key == "escape" {
                        hub.context_menu = None;
                        cx.notify();
                        true
                    } else {
                        false
                    }
                }) {
                    if handled {
                        cx.stop_propagation();
                        cx.notify();
                    }
                }
            },
        ))
    }
}

impl Hub {
    pub(super) fn sync_views(&mut self, cx: &mut Context<Self>) {
        let m = &mut self.model;
        self.detached_inspector_target = self
            .detached_inspector_target
            .filter(|id| m.field.tabs.iter().any(|tab| tab.id == *id && tab.detached));
        let mut visible = match m.page {
            Page::Robot if m.project.is_some() => vec![0],
            Page::Field => m.field.visible(),
            _ => vec![],
        };
        for tab in m.field.tabs.iter().filter(|t| t.detached) {
            let id = tab.id;
            visible.push(id);
            if !self.detached.insert(id) {
                continue;
            }
            let owner = cx.weak_entity();
            let title = tab.title();
            let open = cx.open_window(WindowOptions::default(), move |window, cx| {
                window.set_window_title(&title);
                let weak = owner.clone();
                let window_id = window.window_handle().window_id();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.detached.remove(&id);
                        if hub
                            .context_menu
                            .as_ref()
                            .is_some_and(|menu| menu.window == window_id)
                        {
                            hub.context_menu = None;
                        }
                        hub.model.field.set_detached(id, false);
                        cx.notify();
                    })
                    .ok();
                    true
                });
                let view = cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    let focus = cx.focus_handle();
                    focus.focus(window, cx);
                    Detached { owner, id, focus }
                });
                cx.new(|cx| Root::new(view, window, cx))
            });
            cx.spawn(async move |weak, cx| {
                if let Err(error) = open.await {
                    weak.update(cx, |hub, cx| {
                        hub.detached.remove(&id);
                        hub.model.field.set_detached(id, false);
                        hub.model.fail(error);
                        cx.notify();
                    })
                    .ok();
                }
            })
            .detach();
        }
        self.views.retain(|id, v| {
            if visible.contains(id) {
                true
            } else {
                self.scenes.release(*id);
                v.release(cx);
                false
            }
        });
        if !self.detached.is_empty() && m.page != Page::Field {
            m.prepare_field_geometry();
        }
    }
}
