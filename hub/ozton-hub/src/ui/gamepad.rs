//! Device-aware prompts shared by the shell, text entry and Settings.
use gpui::{prelude::*, *};

use crate::{
    app::controller::{Bindings, Layout, PadButton},
    theme::{ui_px, Palette},
    ui::icon_sized,
};

#[derive(Clone, Copy)]
pub(crate) struct Prompts {
    pub layout: Layout,
    pub bindings: Bindings,
    pub p: Palette,
}

impl Prompts {
    pub fn label(self, button: PadButton) -> &'static str {
        use Layout::*;
        (match self.layout {
            PlayStation => [
                "Cross", "Circle", "Square", "Triangle", "L1", "R1", "L2", "R2",
            ],
            Nintendo => ["B", "A", "Y", "X", "L", "R", "ZL", "ZR"],
            Vex | Deck => ["A", "B", "X", "Y", "L1", "R1", "L2", "R2"],
            Xbox | Auto => ["A", "B", "X", "Y", "LB", "RB", "LT", "RT"],
        })[button as usize]
    }

    pub fn stick(self, right: bool) -> Div {
        self.cap(if right { "R" } else { "L" })
            .rounded_full()
            .border_2()
    }

    pub fn stick_press(self, right: bool) -> Div {
        self.cap(match (self.layout, right) {
            (Layout::Xbox | Layout::Auto | Layout::Nintendo, true) => "RS",
            (Layout::Xbox | Layout::Auto | Layout::Nintendo, false) => "LS",
            (_, true) => "R3",
            (_, false) => "L3",
        })
        .rounded_full()
    }

    pub fn view(self) -> Div {
        self.cap(match self.layout {
            Layout::PlayStation => "Share",
            Layout::Nintendo => "−",
            _ => "View",
        })
    }

    pub fn menu(self) -> Div {
        self.cap(match self.layout {
            Layout::PlayStation => "Options",
            Layout::Nintendo => "+",
            Layout::Vex => "VEX",
            _ => "Menu",
        })
    }

    pub fn cap(self, label: &'static str) -> Div {
        let p = self.p;
        div()
            .flex_none()
            .flex()
            .items_center()
            .justify_center()
            .h(ui_px(21.))
            .min_w(ui_px(21.))
            .px_1()
            .rounded_md()
            .border_1()
            .border_color(p.outline)
            .bg(p.raised)
            .text_size(ui_px(11.))
            .line_height(ui_px(14.))
            .text_color(p.text)
            .font_weight(FontWeight::SEMIBOLD)
            .child(label)
    }

    pub fn dpad(self) -> Div {
        self.cap("").child(icon_sized("dpad", self.p.text, 15.))
    }

    pub fn glyph(self, action: PadButton) -> Div {
        self.physical(self.bindings.button(action))
    }

    pub fn physical(self, button: PadButton) -> Div {
        use PadButton::*;
        let label = self.label(button);
        match button {
            South | East | West | North => {
                let face = self.cap("").rounded_full().w(ui_px(21.)).px_0();
                if self.layout == Layout::PlayStation {
                    let shape = ["close", "circle", "stop", "triangle"][button as usize];
                    face.child(icon_sized(shape, self.p.text, 14.))
                } else {
                    face.child(label)
                }
            }
            LeftBumper | RightBumper => self.cap(label).rounded_t_lg().rounded_b_sm(),
            LeftTrigger | RightTrigger => self.cap(label).rounded_t_sm().rounded_b_lg(),
        }
    }

    pub fn hint(self, glyph: Div, label: &'static str) -> Div {
        div()
            .flex_none()
            .flex()
            .items_center()
            .gap_1p5()
            .text_size(ui_px(12.))
            .text_color(self.p.muted)
            .child(glyph)
            .child(label)
    }

    pub fn pair(self, left: PadButton, right: PadButton) -> Div {
        div()
            .flex()
            .gap_1()
            .child(self.glyph(left))
            .child(self.glyph(right))
    }
}
