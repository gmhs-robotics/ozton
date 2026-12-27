use gpui::{div, prelude::*, FocusHandle, KeyDownEvent, TestAppContext, Window};

use super::{btn, keyboard, pointer, ControllerInput};

#[derive(Default)]
struct Probe {
    clicks: usize,
    focus: Option<FocusHandle>,
    keys: Vec<String>,
}

impl Render for Probe {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let focus = self.focus.get_or_insert_with(|| cx.focus_handle());
        w.focus(focus, cx);
        div()
            .size_full()
            .id("target")
            .track_focus(focus)
            .on_key_down(cx.listener(|this, event: &KeyDownEvent, _, _| {
                this.keys.push(event.keystroke.key.clone())
            }))
            .on_click(cx.listener(|this, _, _, _| this.clicks += 1))
    }
}

#[gpui::test]
fn controller_click_and_text_reach_the_focused_view(cx: &mut TestAppContext) {
    let (probe, cx) = cx.add_window_view(|_, _| Probe::default());
    cx.update(|w, _| w.activate_window());
    cx.run_until_parked();
    cx.update(|w, _| assert!(w.is_window_active()));
    let mut pointer = pointer::Pointer::default();
    for buttons in [btn::A, 0] {
        cx.update(|w, cx| {
            pointer.update(
                ControllerInput {
                    buttons,
                    ..Default::default()
                },
                buttons,
                0.,
                w,
                cx,
            )
        });
        cx.run_until_parked();
    }
    let mut keyboard = keyboard::Keyboard::default();
    for press in [btn::DOWN, btn::A, btn::Y, btn::RIGHT, btn::A, btn::L1] {
        cx.update(|w, cx| keyboard.handle(press, w, cx));
        cx.run_until_parked();
    }
    cx.update(|_, cx| {
        let probe = probe.read(cx);
        assert_eq!(probe.clicks, 1);
        assert_eq!(probe.keys, ["q", "W", "backspace"]);
    });
}
