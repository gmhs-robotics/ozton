//! A detached view observes the same session and clock as the primary window.
use super::*;
use crate::theme::ui_px;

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
                        .flex()
                        .bg(p.bg)
                        .text_color(p.text)
                        .font_family(crate::theme::ui_font())
                        .text_size(ui_px(14.))
                        .child(hub.pane(id, p, w, cx)),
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
                    if hub.handle_replay_key(id, e, window, cx) {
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
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.detached.remove(&id);
                        if let Some(tab) = hub.model.field.tab_mut(id) {
                            tab.detached = false;
                        }
                        cx.notify();
                    })
                    .ok();
                    true
                });
                cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    let focus = cx.focus_handle();
                    focus.focus(window, cx);
                    Detached { owner, id, focus }
                })
            });
            cx.spawn(async move |weak, cx| {
                if let Err(error) = open.await {
                    weak.update(cx, |hub, cx| {
                        hub.detached.remove(&id);
                        if let Some(tab) = hub.model.field.tab_mut(id) {
                            tab.detached = false;
                        }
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
