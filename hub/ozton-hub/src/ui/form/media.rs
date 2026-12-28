use super::*;

impl Form<'_, '_> {
    pub fn progress(&mut self, value: f32) {
        self.push(
            div()
                .h(px(5.))
                .w_full()
                .bg(self.p.raised)
                .rounded_full()
                .overflow_hidden()
                .child(
                    div()
                        .h_full()
                        .rounded_full()
                        .w(relative(value.clamp(0.03, 1.)))
                        .bg(self.p.accent),
                ),
        )
    }
    pub fn progress_indeterminate(&mut self) {
        let offset = if self.cx.reduce_motion() {
            0.34
        } else {
            self.window.request_animation_frame();
            crate::app::feedback::indeterminate_offset()
        };
        self.push(
            div()
                .h(px(5.))
                .w_full()
                .bg(self.p.raised)
                .rounded_full()
                .overflow_hidden()
                .relative()
                .child(
                    div()
                        .absolute()
                        .top_0()
                        .bottom_0()
                        .left(relative(offset))
                        .w(relative(0.32))
                        .rounded_full()
                        .bg(self.p.accent),
                ),
        )
    }
    pub fn plot(&mut self, series: Vec<(Vec<[f64; 2]>, Rgba)>, cursor: Option<f64>) {
        let p = self.p;
        self.push(
            div().h(px(112.)).w_full().bg(p.bg).p_2().child(
                canvas(
                    |_, _, _| (),
                    move |bounds, _, window, _| {
                        let mut min = [f64::INFINITY; 2];
                        let mut max = [f64::NEG_INFINITY; 2];
                        for v in series.iter().flat_map(|(s, _)| s) {
                            for i in 0..2 {
                                min[i] = min[i].min(v[i]);
                                max[i] = max[i].max(v[i]);
                            }
                        }
                        if !min[0].is_finite() {
                            return;
                        }
                        let project = |[x, y]: [f64; 2]| {
                            let fraction = |a: f64, i: usize| {
                                ((a - min[i]) / (max[i] - min[i]).max(f64::EPSILON)) as f32
                            };
                            point(
                                bounds.left() + bounds.size.width * fraction(x, 0),
                                bounds.bottom() - bounds.size.height * fraction(y, 1),
                            )
                        };
                        for (values, color) in series {
                            let mut path = PathBuilder::stroke(px(1.5));
                            let mut start = true;
                            for v in values {
                                if !v.iter().all(|x| x.is_finite()) {
                                    start = true;
                                    continue;
                                }
                                if start {
                                    path.move_to(project(v));
                                    start = false
                                } else {
                                    path.line_to(project(v))
                                }
                            }
                            if let Ok(path) = path.build() {
                                window.paint_path(path, color);
                            }
                        }
                        if let Some(t) = cursor.filter(|t| *t >= min[0] && *t <= max[0]) {
                            let x = project([t, min[1]]).x;
                            let mut path = PathBuilder::stroke(px(1.));
                            path.move_to(point(x, bounds.top()));
                            path.line_to(point(x, bounds.bottom()));
                            if let Ok(path) = path.build() {
                                window.paint_path(path, p.text);
                            }
                        }
                    },
                )
                .size_full(),
            ),
        )
    }
    fn pad(&mut self, key: u64, label: &str, active: bool, joystick: bool) {
        let p = self.p;
        let handle = self.cx.weak_entity();
        self.push(
            div()
                .id(("pad", key))
                .bg(if active { p.accent } else { p.raised })
                .text_color(if active { p.on_action } else { p.text })
                .rounded_md()
                .p_2()
                .flex()
                .items_center()
                .justify_center()
                .child(label.to_owned())
                .when(joystick, |el| {
                    el.relative().size(px(108.)).child(
                        canvas(
                            move |bounds, _, cx| {
                                handle
                                    .update(cx, |hub, _| {
                                        hub.fields.pads.insert(key, bounds);
                                    })
                                    .ok();
                            },
                            |_, _, _, _| {},
                        )
                        .absolute()
                        .size_full(),
                    )
                })
                .when(self.enabled, |el| {
                    el.on_mouse_down(
                        MouseButton::Left,
                        self.cx.listener(move |hub, _, window, cx| {
                            hub.focus.focus(window, cx);
                            hub.fields.held = Some(key);
                            cx.notify();
                        }),
                    )
                }),
        );
    }
    pub fn hold(&mut self, label: &str, active: bool) -> bool {
        let key = self.key(label);
        self.pad(key, label, active, false);
        self.enabled && self.fields.held == Some(key)
    }
    pub fn stick(&mut self, label: &str) -> (i8, i8) {
        let key = self.key(label);
        let active = self.enabled && self.fields.held == Some(key);
        self.pad(key, label, active, true);
        let Some(b) = self.fields.pads.get(&key).filter(|_| active) else {
            return (0, 0);
        };
        let delta = self.window.mouse_position() - b.center();
        let axis = |v: f32| (v.clamp(-1., 1.) * 127.).round() as i8;
        (
            axis(2. * (delta.x / b.size.width)),
            axis(-2. * (delta.y / b.size.height)),
        )
    }
}
