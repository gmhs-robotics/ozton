use std::time::{Duration, Instant};

use super::*;

pub(super) fn text_entry(w: &Window) -> bool {
    w.context_stack()
        .iter()
        .any(|context| context.contains("Input") || context.contains("Terminal"))
}

const DIRECTIONS: u16 = btn::UP | btn::DOWN | btn::LEFT | btn::RIGHT;

#[derive(Default)]
pub(super) struct Repeat {
    next: Option<Instant>,
}

impl Repeat {
    pub(super) fn directions(&mut self, held: u16, pressed: u16) -> u16 {
        let now = Instant::now();
        if held & DIRECTIONS == 0 {
            self.next = None;
        } else if pressed & DIRECTIONS != 0 {
            self.next = Some(now + Duration::from_millis(400));
        } else if self.next.is_some_and(|t| now >= t) {
            self.next = Some(now + Duration::from_millis(90));
            return held & DIRECTIONS;
        }
        0
    }
}

fn key(key: &str, shift: bool, w: &mut Window, cx: &mut App) -> bool {
    let stroke = Keystroke {
        key: key.to_owned(),
        key_char: None,
        modifiers: Modifiers {
            shift,
            ..Default::default()
        },
    };
    let handled = w.dispatch_keystroke(stroke.clone(), cx);
    w.dispatch_event(PlatformInput::KeyUp(KeyUpEvent { keystroke: stroke }), cx);
    handled
}

pub(super) fn send_key(key_name: &str, w: &Window, cx: &mut App) {
    let name = key_name.to_owned();
    w.defer(cx, move |w, cx| {
        if w.is_window_active() {
            key(&name, false, w, cx);
        }
    });
}

// Let lists, menus and text inputs consume arrows first. Otherwise traverse
// GPUI's focus order, including the active modal's focus trap.
pub(super) fn move_focus(pressed: u16, workspace: bool, w: &Window, cx: &mut App) -> bool {
    let Some((mask, name)) = [
        (btn::L2, "tab"),
        (btn::R2, "tab"),
        (btn::UP, "up"),
        (btn::DOWN, "down"),
        (btn::LEFT, "left"),
        (btn::RIGHT, "right"),
    ]
    .into_iter()
    .find(|(mask, _)| pressed & mask != 0) else {
        return false;
    };
    let backward = mask & (btn::UP | btn::LEFT | btn::L2) != 0;
    w.defer(cx, move |w, cx| {
        if !w.is_window_active() {
            return;
        }
        if !workspace && name != "tab" && key(name, false, w, cx) {
            return;
        }
        if !key("tab", backward, w, cx) {
            if backward {
                w.focus_prev(cx);
            } else {
                w.focus_next(cx);
            }
        }
    });
    true
}
