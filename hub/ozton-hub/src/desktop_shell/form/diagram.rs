use super::*;

impl Form<'_, '_> {
    /// Coordinates are fractions of the canvas. Return the held pointer in the same space.
    #[track_caller]
    pub fn diagram(
        &mut self,
        height: f32,
        paths: Vec<(Vec<[f32; 2]>, Rgba)>,
        labels: Vec<([f32; 2], String, Rgba)>,
    ) -> Option<[f32; 2]> {
        let key = self.key("diagram");
        let handle = self.cx.weak_entity();
        let p = self.p;
        let mut area = div()
            .id(("diagram", key))
            .relative()
            .overflow_hidden()
            .bg(p.deep)
            .w_full()
            .h(px(height))
            .flex_none()
            .child(
                canvas(
                    move |bounds, _, cx| {
                        handle
                            .update(cx, |hub, _| {
                                hub.fields.pads.insert(key, bounds);
                            })
                            .ok();
                    },
                    move |bounds, _, window, _| {
                        for (points, color) in paths {
                            let mut path = PathBuilder::stroke(px(1.5));
                            for (i, [x, y]) in points.into_iter().enumerate() {
                                let pt = point(
                                    bounds.left() + bounds.size.width * x,
                                    bounds.top() + bounds.size.height * y,
                                );
                                if i == 0 {
                                    path.move_to(pt)
                                } else {
                                    path.line_to(pt)
                                }
                            }
                            if let Ok(line) = path.build() {
                                window.paint_path(line, color)
                            }
                        }
                    },
                )
                .absolute()
                .size_full(),
            );
        for ([x, y], title, color) in labels {
            area = area.child(
                div()
                    .absolute()
                    .left(relative(x))
                    .top(relative(y))
                    .px_1()
                    .bg(p.raised)
                    .border_1()
                    .border_color(color)
                    .text_color(p.text)
                    .text_size(ui_px(12.))
                    .child(title),
            );
        }
        if self.enabled {
            area = area
                .on_mouse_down(
                    MouseButton::Left,
                    self.cx.listener(move |hub, _, _, cx| {
                        hub.fields.held = Some(key);
                        cx.notify()
                    }),
                )
                .on_mouse_move(self.cx.listener(move |hub, _, _, cx| {
                    if hub.fields.held == Some(key) {
                        cx.notify()
                    }
                }));
        }
        self.push(area);
        let b = self
            .fields
            .pads
            .get(&key)
            .filter(|_| self.enabled && self.fields.held == Some(key))?;
        let pos = self.window.mouse_position() - b.origin;
        Some([
            (pos.x / b.size.width).clamp(0., 1.),
            (pos.y / b.size.height).clamp(0., 1.),
        ])
    }
}
