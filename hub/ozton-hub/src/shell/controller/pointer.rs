use super::*;

#[derive(Default)]
pub(super) struct Pointer {
    position: Option<Point<Pixels>>,
    clicked: bool,
}

impl Pointer {
    pub(super) fn active(&self) -> bool {
        self.position.is_some()
    }

    pub(super) fn context_menu(&mut self, w: &Window, cx: &mut App) {
        let position = self.position.unwrap_or_else(|| w.mouse_position());
        self.position = Some(position);
        w.defer(cx, move |w, cx| {
            if w.is_window_active() {
                w.dispatch_event(
                    PlatformInput::MouseDown(MouseDownEvent {
                        position,
                        button: MouseButton::Right,
                        click_count: 1,
                        ..Default::default()
                    }),
                    cx,
                );
                w.dispatch_event(
                    PlatformInput::MouseUp(MouseUpEvent {
                        position,
                        button: MouseButton::Right,
                        click_count: 1,
                        ..Default::default()
                    }),
                    cx,
                );
            }
        });
    }

    pub(super) fn visible(&self) -> Option<Point<Pixels>> {
        self.position
    }

    pub(super) fn cancel(&mut self, w: &Window, cx: &mut App) {
        if self.clicked {
            // Release outside the window so a disconnect cannot activate the pressed button.
            release(point(px(-1.), px(-1.)), w, cx);
        }
        *self = Self::default();
    }

    pub(super) fn update(
        &mut self,
        input: ControllerInput,
        pressed: u16,
        dt: f64,
        w: &Window,
        cx: &mut App,
    ) {
        if !self.clicked && self.position.is_some_and(|pos| pos != w.mouse_position()) {
            self.position = None;
        }
        let down = pressed & btn::A != 0;
        let up = self.clicked && input.buttons & btn::A == 0;
        let axis = |v: i8| {
            let n = v as f32 / 127.;
            n * n.abs()
        };
        let size = w.viewport_size();
        // At full deflection cross the window in about one second.
        let step = dt.min(0.05) as f32 * f32::from(size.width);
        let dx = axis(input.left_x) * step;
        let dy = -axis(input.left_y) * step;
        let scroll = point(
            px(-axis(input.right_x) * step),
            px(axis(input.right_y) * step),
        );
        if dx == 0. && dy == 0. && scroll == Point::default() && !down && !up {
            return;
        }
        let mut position = self
            .position
            .unwrap_or_else(|| point(size.width / 2., size.height / 2.));
        position.x = (position.x + px(dx)).max(px(0.)).min(size.width - px(1.));
        position.y = (position.y + px(dy)).max(px(0.)).min(size.height - px(1.));
        self.position = Some(position);
        let pressed_button = self.clicked.then_some(MouseButton::Left);
        w.defer(cx, move |w, cx| {
            if !w.is_window_active() {
                return;
            }
            w.dispatch_event(
                PlatformInput::MouseMove(MouseMoveEvent {
                    position,
                    pressed_button,
                    ..Default::default()
                }),
                cx,
            );
            if down {
                w.dispatch_event(
                    PlatformInput::MouseDown(MouseDownEvent {
                        position,
                        button: MouseButton::Left,
                        click_count: 1,
                        ..Default::default()
                    }),
                    cx,
                );
            }
            if scroll != Point::default() {
                w.dispatch_event(
                    PlatformInput::Scroll(ScrollEvent {
                        position,
                        delta: ScrollDelta::Pixels(scroll),
                        ..Default::default()
                    }),
                    cx,
                );
            }
        });
        if up {
            release(position, w, cx);
        }
        self.clicked = down || (self.clicked && !up);
    }
}

fn release(position: Point<Pixels>, w: &Window, cx: &mut App) {
    w.defer(cx, move |w, cx| {
        w.dispatch_event(
            PlatformInput::MouseUp(MouseUpEvent {
                position,
                button: MouseButton::Left,
                click_count: 1,
                ..Default::default()
            }),
            cx,
        );
    });
}
