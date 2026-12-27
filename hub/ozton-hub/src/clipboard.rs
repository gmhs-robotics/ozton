//! Desktop copy actions share GPUI's platform clipboard and selection lifetime.
use gpui::{App, ClipboardItem};

pub fn set_text(cx: &App, text: &str) {
    cx.write_to_clipboard(ClipboardItem::new_string(text.to_owned()));
}
