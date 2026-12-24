use std::{cell::Cell, rc::Rc};

use super::*;
use crate::theme::ui_px;

fn timestamp(t: f64) -> String {
    let cs = (t * 100.).round() as u64;
    format!("{:02}:{:02}.{:02}", cs / 6000, cs / 100 % 60, cs % 100)
}

impl Hub {
    pub(super) fn transport(
        &mut self,
        id: u64,
        duration: f64,
        live: bool,
        p: Palette,
        cx: &mut Context<Self>,
    ) -> Div {
        let tab = self.model.field.tab_mut(id).unwrap();
        use navigator::button;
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
                .child(timestamp(duration))
                .when(live, |el| {
                    el.child(button(
                        ("stop-review", id),
                        "stop",
                        "Stop & review",
                        p,
                        cx,
                        move |hub| hub.model.field.close(id),
                    ))
                });
        }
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
            .child(button(("rewind", id), "rewind", "", p, cx, move |hub| {
                if let Some(r) = hub.model.replay(id) {
                    r.seek(0.);
                }
            }))
            .child(
                button(
                    ("play", id),
                    if r.is_playing() { "pause" } else { "play" },
                    "",
                    Palette {
                        muted: p.on_action,
                        raised: p.yellow,
                        ..p
                    },
                    cx,
                    move |hub| {
                        if let Some(r) = hub.model.replay(id) {
                            r.transport(duration);
                        }
                    },
                )
                .bg(p.accent),
            )
            .child(clock(r.t));
        let right = div()
            .flex()
            .gap_2()
            .items_center()
            .child(clock(duration))
            .child(
                div()
                    .id(("speed", id))
                    .cursor_pointer()
                    .rounded_md()
                    .px_2()
                    .py_1()
                    .bg(p.raised)
                    .child(format!("{}×", r.rate()))
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        if let Some(r) = hub.model.replay(id) {
                            let rate = r.rate();
                            *rate = match *rate {
                                0.25 => 0.5,
                                0.5 => 1.,
                                1. => 2.,
                                2. => 4.,
                                _ => 0.25,
                            };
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
                cx.listener(move |hub, e: &MouseDownEvent, _, cx| {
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
            .child(div().flex_none().child(left))
            .child(track)
            .child(div().flex_none().child(right))
    }
}
