use alacritty_terminal::term::TermMode;
use gpui::Keystroke;

pub(super) fn paste(text: &str, mode: TermMode) -> String {
    // Never let clipboard contents inject the end-of-paste delimiter.
    let text = text.replace(['\x1b', '\0'], "").replace("\r\n", "\n");
    if mode.contains(TermMode::BRACKETED_PASTE) {
        format!("\x1b[200~{text}\x1b[201~")
    } else {
        text.replace('\n', "\r")
    }
}

pub(super) fn encode(k: &Keystroke, mode: TermMode) -> Option<String> {
    let m = k.modifiers;
    if m.platform {
        return None;
    }
    let key = k.key.as_str();
    let modifiers = 1 + u8::from(m.shift) + 2 * u8::from(m.alt) + 4 * u8::from(m.control);
    let cursor = |suffix: &str, application: bool| {
        if modifiers != 1 {
            format!("\x1b[1;{modifiers}{suffix}")
        } else if application {
            format!("\x1bO{suffix}")
        } else {
            format!("\x1b[{suffix}")
        }
    };
    let numbered = |n| {
        if modifiers == 1 {
            format!("\x1b[{n}~")
        } else {
            format!("\x1b[{n};{modifiers}~")
        }
    };
    for (name, suffix) in [
        ("up", "A"),
        ("down", "B"),
        ("right", "C"),
        ("left", "D"),
        ("home", "H"),
        ("end", "F"),
    ] {
        if key == name {
            return Some(cursor(suffix, mode.contains(TermMode::APP_CURSOR)));
        }
    }
    let mut result = match key {
        "enter" | "return" => "\r".into(),
        "escape" => "\x1b".into(),
        "backspace" => "\x7f".into(),
        "tab" if m.shift => "\x1b[Z".into(),
        "tab" => "\t".into(),
        "insert" => return Some(numbered(2)),
        "delete" => return Some(numbered(3)),
        "pageup" => return Some(numbered(5)),
        "pagedown" => return Some(numbered(6)),
        "f1" | "f2" | "f3" | "f4" => {
            return Some(cursor(
                ["P", "Q", "R", "S"][(key.as_bytes()[1] - b'1') as usize],
                true,
            ))
        }
        "f5" | "f6" | "f7" | "f8" | "f9" | "f10" | "f11" | "f12" => {
            return Some(numbered(
                [15, 17, 18, 19, 20, 21, 23, 24][key[1..].parse::<usize>().ok()? - 5],
            ))
        }
        "space" if m.control => "\0".into(),
        "space" => " ".into(),
        _ if m.control && key.len() == 1 => {
            let byte = key.as_bytes()[0].to_ascii_uppercase();
            if !(b'@'..=b'_').contains(&byte) {
                return None;
            }
            char::from(byte & 0x1f).to_string()
        }
        _ => k
            .key_char
            .clone()
            .or_else(|| (key.chars().count() == 1).then(|| key.to_owned()))?,
    };
    if m.alt {
        result.insert(0, '\x1b');
    }
    Some(result)
}

use alacritty_terminal::grid::Scroll;
use gpui::{ClipboardItem, Context, KeyDownEvent, Window};

use super::Shell;
impl Shell {
    pub(super) fn key(&mut self, e: &KeyDownEvent, w: &mut Window, cx: &mut Context<Self>) {
        let k = &e.keystroke;
        let m = k.modifiers;
        if (m.control || m.platform) && k.key == "`" {
            return;
        }
        cx.stop_propagation();
        let shortcut = m.platform || (m.control && m.shift);
        let mode = self
            .session
            .as_ref()
            .map_or(TermMode::empty(), |s| *s.term.lock().mode());
        if shortcut && k.key.eq_ignore_ascii_case("c") {
            if let Some(text) = self
                .session
                .as_ref()
                .and_then(|s| s.term.lock().selection_to_string())
            {
                cx.write_to_clipboard(ClipboardItem::new_string(text));
            }
            return;
        }
        if self.ended.is_some() {
            return;
        }
        if m.shift && matches!(k.key.as_str(), "pageup" | "pagedown") {
            if let Some(session) = &self.session {
                session.term.lock().scroll_display(if k.key == "pageup" {
                    Scroll::PageUp
                } else {
                    Scroll::PageDown
                });
                cx.notify();
            }
            return;
        }
        let input = if shortcut && k.key.eq_ignore_ascii_case("v") {
            cx.read_from_clipboard()
                .and_then(|item| item.text())
                .map(|text| paste(&text, mode))
        } else {
            encode(k, mode)
        };
        if let Some(text) = input {
            if let Some(session) = &self.session {
                {
                    let mut term = session.term.lock();
                    term.scroll_display(Scroll::Bottom);
                    term.selection = None;
                }
                session.send(text);
            } else {
                self.pending.push_str(&text);
            }
            w.prevent_default();
            cx.notify();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{encode, paste, Keystroke, TermMode};

    #[test]
    fn control_keys_and_application_cursor() {
        for (key, expected) in [
            ("ctrl-c", "\x03"),
            ("ctrl-d", "\x04"),
            ("up", "\x1b[A"),
            ("ctrl-left", "\x1b[1;5D"),
        ] {
            assert_eq!(
                encode(&Keystroke::parse(key).unwrap(), TermMode::empty()).as_deref(),
                Some(expected)
            );
        }
        assert_eq!(
            encode(&Keystroke::parse("up").unwrap(), TermMode::APP_CURSOR).unwrap(),
            "\x1bOA"
        );
    }

    #[test]
    fn paste_cannot_terminate_bracketing_early() {
        assert_eq!(
            paste("one\r\n\x1b[201~two", TermMode::BRACKETED_PASTE),
            "\x1b[200~one\n[201~two\x1b[201~"
        );
    }
}
