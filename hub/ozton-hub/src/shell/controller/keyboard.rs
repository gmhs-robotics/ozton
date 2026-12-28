//! Controller text entry leaves focus on the original GPUI input.
use super::*;
const ROWS: [&str; 5] = [
    "1234567890",
    "qwertyuiop",
    "asdfghjkl-",
    "zxcvbnm_./",
    ":@+!?=,#~%",
];

#[derive(Default)]
pub(super) struct Keyboard {
    row: usize,
    col: usize,
    caps: bool,
}

impl Keyboard {
    pub(super) fn handle(&mut self, pressed: u16, w: &Window, cx: &mut Context<Hub>) -> bool {
        let step = |i: usize, n: usize, prev: u16, next: u16| {
            (i + n + usize::from(pressed & next != 0) - usize::from(pressed & prev != 0)) % n
        };
        self.row = step(self.row, ROWS.len(), btn::UP, btn::DOWN);
        self.col = step(self.col, ROWS[0].len(), btn::LEFT, btn::RIGHT);
        if pressed & btn::B != 0 {
            return true;
        }
        if pressed & btn::Y != 0 {
            self.caps = !self.caps;
        }
        if pressed & btn::L1 != 0 {
            send_key("backspace", w, cx);
        }
        if pressed & btn::R1 != 0 {
            send_key("space", w, cx);
        }
        if pressed & btn::A != 0 {
            send_key(&self.letter(self.row, self.col), w, cx);
        }
        false
    }
    fn letter(&self, row: usize, col: usize) -> String {
        let c = ROWS[row].as_bytes()[col] as char;
        if self.caps { c.to_ascii_uppercase() } else { c }.to_string()
    }

    fn row(&self, row: usize, p: Palette) -> Div {
        let keys = (0..ROWS[row].len()).map(|col| {
            let selected = row == self.row && col == self.col;
            div()
                .flex()
                .justify_center()
                .items_center()
                .flex_1()
                .min_w_0()
                .h(px(38.))
                .rounded_md()
                .bg(if selected { p.accent } else { p.raised })
                .text_color(if selected { p.on_action } else { p.text })
                .text_size(px(17.))
                .child(self.letter(row, col))
        });
        div().flex().gap_1().children(keys)
    }

    pub(super) fn render(&self, prompts: Prompts) -> Div {
        use crate::app::controller::PadButton::*;
        let p = prompts.p;
        let hint = div()
            .pt_2()
            .flex()
            .flex_wrap()
            .gap_3()
            .child(prompts.hint(prompts.dpad(), "Move"))
            .children(
                [
                    (South, "Type"),
                    (North, "Shift"),
                    (LeftBumper, "Delete"),
                    (RightBumper, "Space"),
                    (East, "Done"),
                ]
                .map(|(button, label)| prompts.hint(prompts.glyph(button), label)),
            );
        let board = div()
            .w(px(590.))
            .max_w_full()
            .flex()
            .flex_col()
            .p_3()
            .gap_1()
            .rounded_lg()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .children((0..ROWS.len()).map(|row| self.row(row, p)))
            .child(hint);
        div()
            .absolute()
            .bottom_3()
            .left_0()
            .right_0()
            .flex()
            .justify_center()
            .child(board)
    }
}
