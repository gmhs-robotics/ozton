//! Device picks and the chassis tag follow the camera of the displayed frame.
use gpui_component::tooltip::Tooltip;

use super::*;

impl Hub {
    pub(super) fn overlay_markers(
        &self,
        mut scene: Div,
        matrix: glam::Mat4,
        rect: emath::Rect,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let markers = self.model.markers(matrix, rect);
        let tag = self.model.tag_outline(matrix, rect);
        let directions = markers
            .iter()
            .filter_map(|m| Some((m.position, m.direction?)))
            .collect::<Vec<_>>();
        if let Some((id, points)) = &tag {
            let center = points[0].lerp(points[1], 0.5);
            scene = scene.child(
                div()
                    .absolute()
                    .left(px(center.x - 20.))
                    .top(px(center.y - 20.))
                    .text_color(p.yellow)
                    .child(format!("Tag {id}")),
            );
        }
        scene = scene.child(
            canvas(
                |_, _, _| {},
                move |b, _, w, _| {
                    let pos = |pt: emath::Pos2| b.origin + point(px(pt.x), px(pt.y));
                    if let Some((_, points)) = tag {
                        let mut path = PathBuilder::stroke(px(1.5));
                        path.move_to(pos(points[0]));
                        for pt in &points[1..] {
                            path.line_to(pos(*pt));
                        }
                        path.close();
                        if let Ok(path) = path.build() {
                            w.paint_path(path, p.yellow);
                        }
                    }
                    for (start, dir) in directions {
                        let mut line = PathBuilder::stroke(px(2.));
                        line.move_to(pos(start));
                        line.line_to(pos(start + dir * 24.));
                        if let Ok(path) = line.build() {
                            w.paint_path(path, p.accent);
                        }
                    }
                },
            )
            .absolute()
            .size_full(),
        );
        let editable = !self.model.deployment.busy() && !self.model.description.editing_device();
        for (index, m) in markers.into_iter().enumerate() {
            let label = format!("{} · Port {}", m.label, m.port);
            scene = scene.child(
                div()
                    .id(("device", index))
                    .absolute()
                    .left(px(m.position.x - 11.))
                    .top(px(m.position.y - 11.))
                    .size(px(22.))
                    .rounded_full()
                    .bg(p.panel)
                    .flex()
                    .items_center()
                    .justify_center()
                    .border_2()
                    .border_color(if m.editing { p.yellow } else { p.blue })
                    .text_size(px(11.))
                    .child(m.port.to_string())
                    .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
                    .when(editable, |el| {
                        el.cursor_pointer()
                            .hover(move |el| el.border_color(p.accent))
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                hub.model.editor.section = 0;
                                hub.model.description.select_device(&m.key);
                                hub.model.field.hide_sidebar = false;
                                hub.model.field.show_inspector_drawer = true;
                                cx.notify();
                            }))
                    }),
            );
        }
        scene
    }
}
