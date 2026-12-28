use super::*;

pub(super) fn text_entry(w: &Window) -> bool {
    w.context_stack()
        .iter()
        .any(|context| context.contains("Input") || context.contains("Terminal"))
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

// Mark the synthetic keystroke only while it is being dispatched. A real
// keyboard or mouse event can take over on the very next event.
fn forward(w: &Window, cx: &mut Context<Hub>, f: impl FnOnce(&mut Window, &mut App) + 'static) {
    let hub = cx.weak_entity();
    let focus = w.focused(cx);
    w.defer(cx, move |w, cx| {
        if w.is_window_active()
            && w.focused(cx) == focus
            && hub.update(cx, |hub, _| hub.input.forwarding = true).is_ok()
        {
            f(w, cx);
            _ = hub.update(cx, |hub, _| hub.input.forwarding = false);
        }
    });
}

pub(super) fn send_key(key_name: &str, w: &Window, cx: &mut Context<Hub>) {
    let name = key_name.to_owned();
    forward(w, cx, move |w, cx| {
        key(&name, false, w, cx);
    });
}

/// Deliver native navigation keys to the focused widget. GPUI Kit owns
/// list selection, focus traps and revealing a tab stop inside a scroll area.
pub(super) fn traverse(key_name: &'static str, backward: bool, w: &Window, cx: &mut Context<Hub>) {
    forward(w, cx, move |w, cx| {
        if key_name != "tab" && key(key_name, false, w, cx) {
            return;
        }
        if !key("tab", backward, w, cx) {
            if backward {
                w.focus_prev(cx)
            } else {
                w.focus_next(cx)
            }
        }
    });
}

pub(super) fn popup(w: &Window) -> bool {
    w.context_stack()
        .iter()
        .any(|ctx| ctx.contains("PopupMenu"))
}
