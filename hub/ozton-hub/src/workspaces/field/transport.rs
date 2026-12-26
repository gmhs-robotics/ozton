use std::{cell::Cell, rc::Rc};

use gpui::{prelude::*, *};

use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{icons::icon, Button},
    workspaces::field::{Data, Source},
};

fn timestamp(t: f64) -> String {
    let cs = (t * 100.).round() as u64;
    format!("{:02}:{:02}.{:02}", cs / 6000, cs / 100 % 60, cs % 100)
}

impl Hub {
    pub(crate) fn transport(
        &mut self,
        id: u64,
        duration: f64,
        live: bool,
        p: Palette,
        cx: &mut Context<Self>,
    ) -> Div {
        let compact = self.views.get(&id).is_some_and(|pane| {
            f32::from(pane.bounds.get().size.width) < 370. * self.model.prefs.ui_scale()
        });
        let pane_focus = self.views.get(&id).and_then(|v| v.focus.clone());
        let tab = self.model.field.tab_mut(id).unwrap();
        let detached = tab.detached;
        let focus_pane = move |hub: &mut Self, w: &mut Window, cx: &mut Context<Self>| {
            if let Some(focus) = &pane_focus {
                focus.focus(w, cx);
            } else {
                hub.focus.focus(w, cx);
            }
            if !detached {
                hub.model.field.focus(id);
            }
        };
        let btn = |elem_id: (&'static str, u64),
                   glyph: &str,
                   label: &'static str,
                   kind: Button,
                   action: Box<dyn Fn(&mut Hub) + 'static>| {
            let focus = focus_pane.clone();
            kind.render(elem_id, true, p)
                .when(label.is_empty(), |el| el.w(ui_px(32.)).px_0())
                .child(icon(
                    glyph,
                    if kind == Button::Primary {
                        p.on_action
                    } else {
                        p.muted
                    },
                ))
                .when(!label.is_empty(), |el| el.child(label))
                .on_click(cx.listener(move |hub, _, window, cx| {
                    focus(hub, window, cx);
                    hub.menu = None;
                    action(hub);
                    cx.notify();
                }))
        };
        if !matches!(tab.source, Source::Replay { .. }) {
            return div()
                .flex()
                .items_center()
                .gap_3()
                .px_4()
                .h(ui_px(56.))
                .bg(p.panel)
                .border_t_1()
                .border_color(p.border)
                .on_mouse_down(
                    MouseButton::Right,
                    cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        let items = hub.transport_menu_items(id, duration);
                        hub.open_context_menu(e.position, items, w, cx);
                    }),
                )
                .child(timestamp(duration))
                .when(live, |el| {
                    el.child(btn(
                        ("stop-review", id),
                        "stop",
                        "Stop & review",
                        Button::Quiet,
                        Box::new(move |hub| hub.model.field.close(id)),
                    ))
                });
        }
        let load_progress = tab.load_progress();
        let loaded_fraction = load_progress.map(|(read, total)| {
            if total == 0 {
                0.0
            } else {
                (read as f64 / total as f64).clamp(0.0, 1.0) as f32
            }
        });
        let loading_label = load_progress.map(|(read, total)| {
            if total == 0 {
                "Loading…".to_owned()
            } else {
                let pct = ((read as f64 / total as f64).clamp(0.0, 1.0) * 100.0).round() as u8;
                format!("Loading {pct}%")
            }
        });
        let r = &mut tab.replay;
        let total = duration.max(f64::EPSILON);
        let fraction = (r.t / total).clamp(0., 1.) as f32;
        let marks = if let Some(Data::Telemetry(data)) = &tab.data {
            data.session
                .iter()
                .flat_map(|s| s.event_indices.iter().filter_map(|i| s.rows[*i].time))
                .map(|t| (t / total) as f32)
                .collect::<Vec<_>>()
        } else {
            vec![]
        };
        let clock = |t| {
            div()
                .font_family(crate::theme::mono_font())
                .text_size(ui_px(12.))
                .child(timestamp(t))
        };
        let left = div()
            .flex()
            .gap_2()
            .items_center()
            .child(
                btn(
                    ("rewind", id),
                    "rewind",
                    "",
                    Button::Quiet,
                    Box::new(move |hub| {
                        if let Some(r) = hub.model.replay(id) {
                            r.seek(0.);
                        }
                    }),
                )
                .aria_label("Rewind")
                .tooltip(|w, cx| gpui_component::tooltip::Tooltip::new("Rewind (0)").build(w, cx)),
            )
            .child(
                btn(
                    ("play", id),
                    if r.is_playing() { "pause" } else { "play" },
                    "",
                    Button::Primary,
                    Box::new(move |hub| {
                        if let Some(r) = hub.model.replay(id) {
                            r.transport(duration);
                        }
                    }),
                )
                .aria_label("Play or pause")
                .tooltip(|w, cx| {
                    gpui_component::tooltip::Tooltip::new("Play or pause (Space)").build(w, cx)
                }),
            )
            .child(clock(r.t).id(("replay-position", id)).when(compact, |el| {
                el.tooltip(move |w, cx| {
                    gpui_component::tooltip::Tooltip::new(format!(
                        "Duration {}",
                        timestamp(duration)
                    ))
                    .build(w, cx)
                })
            }));
        let speed_focus = focus_pane.clone();
        let right = div()
            .flex()
            .gap_2()
            .items_center()
            .when(!compact, |el| {
                el.child(clock(duration))
                    .when_some(loading_label, |el, label| {
                        el.child(
                            div()
                                .font_family(crate::theme::mono_font())
                                .text_size(ui_px(11.))
                                .text_color(p.muted)
                                .child(label),
                        )
                    })
            })
            .child(
                Button::Secondary
                    .render(("speed", id), true, p)
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Change playback speed").build(w, cx)
                    })
                    .child(format!("{}×", r.rate()))
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        speed_focus(hub, window, cx);
                        if let Some(r) = hub.model.replay(id) {
                            r.cycle_speed();
                            cx.notify();
                        }
                    })),
            );
        let area = Rc::new(Cell::new(Bounds::<Pixels>::default()));
        let measure = area.clone();
        let seek = move |hub: &mut Self, position: Point<Pixels>| {
            let b = area.get();
            let fraction = ((position.x - b.left()) / b.size.width).clamp(0., 1.);
            if let Some(r) = hub.model.replay(id) {
                r.seek(duration * f64::from(fraction));
            }
        };
        let click = seek.clone();
        let track_focus = focus_pane;
        let track = div()
            .id(("track", id))
            .relative()
            .flex_1()
            .h(ui_px(36.))
            .cursor_pointer()
            .child(
                canvas(
                    move |b, _, _| measure.set(b),
                    move |b, _, w, _| {
                        let y = b.center().y;
                        let width = b.size.width * fraction;
                        if let Some(loaded) = loaded_fraction {
                            w.paint_quad(fill(
                                Bounds::new(
                                    point(b.left(), y + px(4.)),
                                    size(b.size.width * loaded, px(2.)),
                                ),
                                p.dim,
                            ));
                        }
                        let mut bar = |x: Pixels, width: Pixels, h: f32, color: Rgba| {
                            w.paint_quad(fill(
                                Bounds::new(point(x, y - px(h * 0.5)), size(width, px(h))),
                                color,
                            ));
                        };
                        bar(b.left(), b.size.width, 4., p.border);
                        bar(b.left(), width, 4., p.accent);
                        for t in marks {
                            bar(b.left() + b.size.width * t, px(1.), 10., p.dim);
                        }
                        bar(b.left() + width - px(2.), px(4.), 16., p.accent);
                    },
                )
                .size_full(),
            )
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |hub, e: &MouseDownEvent, window, cx| {
                    track_focus(hub, window, cx);
                    click(hub, e.position);
                    cx.notify();
                }),
            )
            .on_mouse_move(cx.listener(move |hub, e: &MouseMoveEvent, _, cx| {
                if e.dragging() {
                    seek(hub, e.position);
                    cx.notify();
                }
            }));
        div()
            .flex()
            .items_center()
            .when_else(compact, |el| el.gap_1().px_1(), |el| el.gap_3().px_4())
            .h(ui_px(56.))
            .flex_none()
            .bg(p.panel)
            .border_t_1()
            .border_color(p.border)
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    let items = hub.transport_menu_items(id, duration);
                    hub.open_context_menu(e.position, items, w, cx);
                }),
            )
            .child(div().flex_none().child(left))
            .child(track)
            .child(div().flex_none().child(right))
    }
}
