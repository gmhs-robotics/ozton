//! Cross-platform clipboard and folder-open helpers (with Wayland/X11 CLI fallbacks on Linux).
use std::{
    cell::RefCell,
    io::Write,
    path::Path,
    process::{Command, Stdio},
};

thread_local! {
    // On X11, keep a selection owner alive so other applications can paste.
    static CLIPBOARD: RefCell<Option<arboard::Clipboard>> = const { RefCell::new(None) };
}

fn with_clipboard<T>(action: impl FnOnce(&mut arboard::Clipboard) -> Option<T>) -> Option<T> {
    CLIPBOARD.with(|clipboard| {
        let mut clipboard = clipboard.borrow_mut();
        if clipboard.is_none() {
            *clipboard = arboard::Clipboard::new().ok();
        }
        action(clipboard.as_mut()?)
    })
}

/// Writes text to the OS clipboard using `arboard`, falling back to `wl-copy` / `xclip` / `xsel`.
pub fn set_text(text: &str) -> bool {
    if with_clipboard(|clipboard| clipboard.set_text(text.to_owned()).ok()).is_some() {
        return true;
    }
    if cfg!(target_os = "linux") {
        let try_tool = |program: &str, args: &[&str]| -> bool {
            let Ok(mut child) = Command::new(program)
                .args(args)
                .stdin(Stdio::piped())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
            else {
                return false;
            };
            if let Some(mut stdin) = child.stdin.take() {
                let _ = stdin.write_all(text.as_bytes());
            }
            // Do not block UI waiting on `wl-copy` selection owner child unless quick.
            let _ = child.try_wait();
            true
        };
        if std::env::var_os("WAYLAND_DISPLAY").is_some_and(|display| !display.is_empty())
            && try_tool("wl-copy", &[])
        {
            return true;
        }
        if try_tool("xclip", &["-selection", "clipboard", "-in"])
            || try_tool("xsel", &["--clipboard", "--input"])
        {
            return true;
        }
    }
    false
}

/// Opens the directory containing `path` (or `path` itself if it is a directory) in the OS file manager.
pub fn open_folder(path: &Path) {
    let dir = if path.is_dir() {
        path
    } else {
        path.parent().unwrap_or(path)
    };
    let program = if cfg!(target_os = "macos") {
        "open"
    } else if cfg!(target_os = "windows") {
        "explorer"
    } else {
        "xdg-open"
    };
    let _ = Command::new(program)
        .arg(dir)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();
}
