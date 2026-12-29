mod controls;
mod summary;
pub(super) use controls::with_controls;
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
    game: ozton_simulator::games::ProjectGame,
    n: &Node,
    view: &graph::View,
    p: Palette,
    selected: bool,
    live: bool,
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
        .min_h(unit(graph::height(n)))
        .text_size(unit(13.))
        .text_color(p.text)
        .cursor_grab()
        .child(
            div()
                .absolute()
                .inset_0()
                .rounded(unit(9.))
                .shadow_md()
                .bg(p.panel)
                .border_1()
                .border_color(edge),
        )
        .child(
            div()
                .absolute()
                .top(px(1.))
                .left(px(1.))
                .right(px(1.))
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
                    .top(unit(y - 10.))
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
                    .top(unit(y - 6.))
                    .left(unit(if output { w - 6. } else { -6. }))
                    .size(unit(12.))
                    .rounded_full()
                    .border(unit(2.))
                    .border_color(c)
                    .bg(if connected { c } else { p.deep })
                    .cursor_crosshair(),
            );
    }
    card
}
