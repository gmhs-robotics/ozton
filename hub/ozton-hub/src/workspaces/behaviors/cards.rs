mod summary;
use summary::subtitle;
use Op::*;

use super::*;
pub(super) fn tint(op: &Op, p: Palette) -> Rgba {
    match op {
        GameItem { .. } | Sequence { .. } | Curve { .. } => p.yellow,
        Op::Action { .. } | Partner { .. } => p.green,
        Assert { .. } | Fail { .. } => p.danger,
        Group { .. }
        | All
        | Any
        | Not
        | Branch
        | Edge
        | Stable { .. }
        | Count { .. }
        | Cooldown { .. } => p.blue.blend(p.danger.alpha(0.45)),
        _ => p.blue,
    }
}
pub(super) fn color(k: Kind, p: Palette) -> Rgba {
    match k {
        Kind::Signal => p.muted,
        Kind::Release => p.green,
        Kind::Items => p.yellow,
        Kind::Flight => p.blue,
    }
}
pub(super) fn card(
    game: ozton_sim_core::games::ProjectGame,
    n: &Node,
    view: &graph::View,
    p: Palette,
    selected: bool,
    live: bool,
    cx: &Context<Hub>,
) -> Div {
    let at = view.screen(graph::position(n));
    let z = view.zoom;
    let unit = |x: f32| px(x * z);
    let tint = tint(&n.op, p);
    let edge = if selected {
        p.accent
    } else if live {
        p.green
    } else {
        p.border
    };
    let w = graph::WIDTH;
    let mut card = div()
        .absolute()
        .top(px(at.y))
        .left(px(at.x))
        .w(unit(w))
        .h(unit(graph::height(n)))
        .text_size(unit(13.))
        .text_color(p.text)
        .rounded(unit(9.))
        .shadow_md()
        .bg(p.panel)
        .border_1()
        .border_color(edge)
        .cursor_grab()
        .child(
            div()
                .absolute()
                .top_0()
                .left_0()
                .w_full()
                .h(unit(29.))
                .rounded_t(unit(8.))
                .bg(p.panel.blend(tint.alpha(0.4)))
                .flex()
                .items_center()
                .gap(unit(7.))
                .px(unit(10.))
                .font_weight(FontWeight::SEMIBOLD)
                .child(div().size(unit(7.)).rounded_full().flex_none().bg(if live {
                    p.green
                } else {
                    tint
                }))
                .child(div().min_w_0().truncate().child(n.id.clone())),
        )
        .child(
            div()
                .absolute()
                .top(unit(32.))
                .left(unit(9.))
                .right(unit(9.))
                .h(unit(21.))
                .flex()
                .items_center()
                .text_size(unit(12.))
                .text_color(p.muted)
                .child(div().truncate().child(subtitle(game, &n.op))),
        );
    let mut row = div()
        .absolute()
        .bottom(unit(6.))
        .left(unit(7.))
        .right(unit(7.))
        .h(unit(23.))
        .flex()
        .gap(unit(3.))
        .text_size(unit(11.));
    for (label, action) in graph::controls(game, &n.op) {
        let id = n.id.clone();
        row = row.child(
            div()
                .id(SharedString::from(format!("quick-{id}-{label}")))
                .flex_1()
                .flex()
                .justify_center()
                .items_center()
                .rounded(unit(4.))
                .cursor_pointer()
                .bg(p.raised)
                .hover(move |s| s.bg(tint.alpha(0.3)))
                .child(label)
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(move |h, _, _, cx| {
                        cx.stop_propagation();
                        h.model.behaviors.quick(&id, action);
                        cx.notify();
                    }),
                ),
        );
    }
    card = card.child(row);
    let inputs = ports::inputs(n);
    for (socket, (kind, title)) in ports::output(n)
        .map(|o| (Socket::Out, o))
        .into_iter()
        .chain(
            inputs
                .into_iter()
                .enumerate()
                .map(|(i, v)| (Socket::In(i), v)),
        )
    {
        let output = socket == Socket::Out;
        let y = (graph::endpoint(n, socket) - graph::position(n)).y;
        let connected = output
            || n.inputs
                .iter()
                .enumerate()
                .any(|(i, id)| !id.is_empty() && socket == Socket::In(ports::socket_index(n, i)));
        let c = color(kind, p);
        card = card
            .child(
                div()
                    .absolute()
                    .top(unit(y - 10.) - px(1.))
                    .h(unit(20.))
                    .left(unit(12.))
                    .right(unit(12.))
                    .flex()
                    .items_center()
                    .when(output, |el| el.justify_end())
                    .text_color(if connected { p.text } else { p.dim })
                    .child(title),
            )
            .child(
                div()
                    .absolute()
                    .top(unit(y - 6.) - px(1.))
                    .left(unit(if output { w - 6. } else { -6. }) - px(1.))
                    .size(unit(12.))
                    .rounded_full()
                    .border_2()
                    .border_color(c)
                    .bg(if connected { c } else { p.deep })
                    .cursor_crosshair(),
            );
    }
    card
}

pub(super) fn item_editor(n: &Node, view: &graph::View, p: Palette, form: Div) -> impl IntoElement {
    let at = view.screen(graph::position(n));
    let size = view.size();
    let card_height = graph::height(n) * view.zoom;
    let width = 300_f32.min(size.x.max(1.));
    let below = size.y - at.y - card_height;
    let above = below < 260. && at.y > below;
    let available = if above { at.y } else { below };
    div()
        .id(SharedString::from(format!("item-editor-{}", n.id)))
        .absolute()
        .when(above, |el| {
            el.bottom(px(card_height) - px(1.)).rounded_t_lg()
        })
        .when(!above, |el| el.top(px(card_height) - px(1.)).rounded_b_lg())
        .left(px(at.x.clamp(0., (size.x - width).max(0.)) - at.x) - px(1.))
        .w(px(width))
        .max_h(px(available.clamp(1., 540.)))
        .overflow_y_scroll()
        .occlude()
        .cursor_default()
        .p_3()
        .border_1()
        .border_color(p.accent)
        .bg(p.panel)
        .text_size(ui_px(13.))
        .child(form)
        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
        .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
        .on_scroll(|_, _, cx| cx.stop_propagation())
}
