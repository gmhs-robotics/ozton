use std::rc::Rc;

use super::*;
use crate::{
    app::journal::line::{parse_header, LineKind},
    terminal::{Terminal, TerminalSnapshot},
};

pub(super) struct Output {
    pub snapshot: Rc<TerminalSnapshot>,
    pub list: ListState,
}

impl Output {
    pub fn new(terminal: &Terminal) -> Self {
        let snapshot = Rc::new(terminal.snapshot());
        let list = ListState::new(snapshot.lines.len(), ListAlignment::Top, px(0.));
        Self { snapshot, list }
    }

    pub fn sync(&mut self, terminal: &Terminal, opened: bool) {
        let changed = !self.snapshot.current(terminal);
        if changed {
            let next = terminal.snapshot();
            if self.snapshot.matches_filter(terminal) {
                let removed = next
                    .lines
                    .first()
                    .map_or(self.snapshot.lines.len(), |first| {
                        self.snapshot.lines.partition_point(|line| line.0 < first.0)
                    });
                if removed > 0 {
                    self.list.splice(0..removed, 0);
                }
                let kept = self.list.item_count();
                if kept < next.lines.len() {
                    self.list.splice(kept..kept, next.lines.len() - kept);
                }
            } else {
                self.list.reset(next.lines.len());
            }
            self.snapshot = Rc::new(next);
        }
        if terminal.follow_tail && (opened || changed) {
            self.list.scroll_to_end();
        }
    }

    pub fn render(&self, p: Palette, unfiltered: bool) -> Div {
        let snap = self.snapshot.clone();
        let body = div()
            .flex_1()
            .min_h_0()
            .bg(p.deep)
            .font_family(crate::theme::mono_font())
            .text_size(ui_px(12.))
            .py_1p5();
        if snap.lines.is_empty() {
            return body.child(div().px_3().py_2().text_color(p.dim).child(if unfiltered {
                "No output yet. Build, upload, or run a command below."
            } else {
                "No lines match the current filter."
            }));
        }
        body.child(
            list(self.list.clone(), move |index, _, _| {
                let (_, kind, line) = &snap.lines[index];
                let (fg, row_bg, stripe) = match kind {
                    LineKind::Error => (p.red, rgba(0xE0414A18), Some(p.red)),
                    LineKind::Warning => (p.yellow, rgba(0xEBC32814), Some(p.yellow)),
                    LineKind::Success => (p.green, rgba(0x00000000), None),
                    LineKind::Build => (p.text, rgba(0x00000000), None),
                    LineKind::Info => (p.muted, rgba(0x00000000), None),
                };
                div()
                    .flex()
                    .w_full()
                    .px_3()
                    .py(ui_px(1.))
                    .bg(row_bg)
                    .when_some(stripe, |el, color| el.border_l_2().border_color(color))
                    .text_color(fg)
                    .child(div().min_w_0().flex_1().child(line.clone()))
                    .when(
                        *kind == LineKind::Error
                            && parse_header(line).2 == ozton_analysis::deploy::CARGO_MISSING,
                        |row| {
                            row.child(
                                div()
                                    .id(("install-rust", index))
                                    .ml_2()
                                    .text_color(p.blue)
                                    .cursor_pointer()
                                    .hover(|style| style.underline())
                                    .child("Install Rust…")
                                    .on_click(|_, _, cx| cx.open_url("https://rustup.rs/")),
                            )
                        },
                    )
                    .into_any_element()
            })
            .size_full(),
        )
    }
}
