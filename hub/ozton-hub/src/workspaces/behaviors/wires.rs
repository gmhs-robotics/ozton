use super::*;

pub(super) fn background(
    editor: &behaviors::Editor,
    p: Palette,
    active: &[String],
    cx: &Context<Hub>,
) -> impl IntoElement {
    let view = &editor.view;
    let mut wires = vec![];
    let by_id = |id: &str| editor.nodes().iter().find(|n| n.id == id);
    let endpoint = |n: &Node, s| view.screen(graph::endpoint(n, s));
    for n in editor.nodes() {
        for (i, id) in n.inputs.iter().enumerate() {
            let Some(source) = by_id(id) else { continue };
            let Some((kind, _)) = ports::output(source) else {
                continue;
            };
            let start = endpoint(source, Socket::Out);
            let end = endpoint(n, Socket::In(ports::socket_index(n, i)));
            let c = if active.contains(id) {
                p.green
            } else {
                cards::color(kind, p)
            };
            let emphasized =
                editor.selected == *id || editor.selected == n.id || active.contains(id);
            wires.push((
                start,
                end,
                c.opacity(if emphasized { 1. } else { 0.72 }),
                emphasized,
            ));
        }
    }
    if let Some((id, port, cursor)) = view.wire() {
        if let Some(n) = by_id(id) {
            let point = endpoint(n, port);
            let (a, b) = if port == Socket::Out {
                (point, cursor)
            } else {
                (cursor, point)
            };
            wires.push((a, b, p.accent, true));
        }
    }
    let handle = cx.weak_entity();
    let zoom = view.zoom;
    let offset = view.offset;
    canvas(
        move |bounds, _, cx| {
            handle
                .update(cx, |hub, cx| {
                    if hub.model.behaviors.set_canvas_bounds(bounds) {
                        cx.notify()
                    }
                })
                .ok();
        },
        move |bounds, _, window, _| {
            let local = |pt: Vec2| bounds.origin + point(px(pt.x), px(pt.y));
            let mut step = 26. * zoom;
            while step < 15. {
                step *= 2.
            }
            let mut x = offset.x.rem_euclid(step);
            while x < f32::from(bounds.size.width) {
                let mut y = offset.y.rem_euclid(step);
                while y < f32::from(bounds.size.height) {
                    window.paint_quad(
                        fill(
                            Bounds::new(local(Vec2::new(x, y)), size(px(2.), px(2.))),
                            p.outline.opacity(0.35),
                        )
                        .corner_radii(px(1.)),
                    );
                    y += step;
                }
                x += step;
            }
            for (a, b, c, bright) in wires {
                let mut path =
                    PathBuilder::stroke(px((if bright { 3. } else { 2. }) * zoom.clamp(0.6, 1.4)));
                path.move_to(local(a));
                let tangent = Vec2::X * ((a.x - b.x).abs() * 0.52).max(42. * zoom);
                path.cubic_bezier_to(local(b), local(a + tangent), local(b - tangent));
                if let Ok(line) = path.build() {
                    window.paint_path(line, c)
                }
            }
        },
    )
    .absolute()
    .size_full()
}
