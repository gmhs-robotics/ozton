use super::*;
impl Hub {
    pub(super) fn graph_board(
        &self,
        board_width: f32,
        p: Palette,
        active: &[String],
        mut item_form: Option<Div>,
        cx: &Context<Self>,
    ) -> Div {
        let editor = &self.model.behaviors;
        let view = &editor.view;
        let mut board = div()
            .id("behavior-graph")
            .absolute()
            .size_full()
            .overflow_hidden()
            .bg(p.deep)
            .child(wires::background(editor, p, active, cx));
        for n in editor.ordered() {
            let selected = editor.selected == n.id;
            let mut card = cards::card(
                editor.game,
                n,
                view,
                p,
                selected,
                active.contains(&n.id),
                cx,
            );
            if selected {
                if let Some(form) = item_form.take() {
                    card = card.child(cards::item_editor(n, view, p, form));
                }
            }
            board = board.child(card);
        }
        if editor.nodes().is_empty() {
            let msg = if editor.name.is_empty() {
                "Choose New profile above to get started."
            } else {
                "Right-click or choose Add node to build a behavior."
            };
            board = board.child(
                div()
                    .absolute()
                    .size_full()
                    .flex()
                    .flex_col()
                    .items_center()
                    .justify_center()
                    .gap_3()
                    .child(icon("nodes", p.accent))
                    .child(
                        div()
                            .font_weight(FontWeight::SEMIBOLD)
                            .child("Build a behavior"),
                    )
                    .child(div().text_color(p.dim).child(msg))
                    .when(
                        !editor.name.is_empty() && editor.game.item_node().is_some(),
                        |el| {
                            el.child(
                                div()
                                    .id("starter-chain")
                                    .bg(p.accent)
                                    .text_color(p.on_action)
                                    .rounded_md()
                                    .px_3()
                                    .py_2()
                                    .cursor_pointer()
                                    .child("Insert a game example")
                                    .on_mouse_down(
                                        MouseButton::Left,
                                        cx.listener(|h, _, _, cx| {
                                            cx.stop_propagation();
                                            h.model.behaviors.starter();
                                            cx.notify()
                                        }),
                                    ),
                            )
                        },
                    ),
            );
        }
        for button in [MouseButton::Left, MouseButton::Middle, MouseButton::Right] {
            board = board.on_mouse_down(
                button,
                cx.listener(move |h, e: &MouseDownEvent, w, cx| {
                    if button == MouseButton::Right {
                        cx.stop_propagation();
                    }
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    let ed = &mut h.model.behaviors;
                    ed.down(
                        ed.view.local(e.position),
                        button == MouseButton::Middle,
                        button == MouseButton::Right,
                    );
                    cx.notify()
                }),
            );
            if button != MouseButton::Right {
                board = board
                    .on_mouse_up(
                        button,
                        cx.listener(|h, e: &MouseUpEvent, _, cx| {
                            let ed = &mut h.model.behaviors;
                            ed.release(ed.view.local(e.position));
                            cx.notify()
                        }),
                    )
                    .on_mouse_up_out(
                        button,
                        cx.listener(|h, _, _, cx| {
                            if h.model.behaviors.view.wire().is_some() {
                                cx.notify()
                            }
                            h.model.behaviors.view.stop_drag()
                        }),
                    );
            }
        }
        board = board
            .on_mouse_move(cx.listener(|h, e: &MouseMoveEvent, _, cx| {
                let ed = &mut h.model.behaviors;
                if ed.motion(ed.view.local(e.position)) {
                    cx.notify()
                }
            }))
            .on_scroll(cx.listener(|h, e: &ScrollEvent, _, cx| {
                let view = &mut h.model.behaviors.view;
                let wheel = f32::from(e.delta.pixel_delta(px(36.)).y);
                view.zoom_at(view.local(e.position), (wheel * 0.0015).exp());
                cx.stop_propagation();
                cx.notify()
            }))
            .on_pinch(cx.listener(|h, e: &PinchEvent, _, cx| {
                let view = &mut h.model.behaviors.view;
                view.zoom_at(view.local(e.position), 1. + e.delta);
                cx.notify()
            }));
        div()
            .relative()
            .flex_1()
            .min_h_0()
            .overflow_hidden()
            .child(board)
            .child(self.properties_toggle_button(board_width, p, cx))
            .children(self.canvas_error_pill(p))
            .child(self.floating_node_toolbar(board_width, p, cx))
            .when_some(view.menu, |el, menu| el.child(self.add_menu(menu, p, cx)))
    }
}
