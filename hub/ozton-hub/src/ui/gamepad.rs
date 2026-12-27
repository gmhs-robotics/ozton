//! Device-aware prompts shared by the shell, text entry and Settings.
use gpui::{prelude::*, *};

use crate::{
    app::controller::{Bindings, Layout, PadButton},
    theme::{ui_px, Palette},
};
mod vectors;
use vectors::*;

const SIZE: f32 = 24.;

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

    fn cap(self, width: f32, height: f32) -> Div {
        div()
            .flex_none()
            .flex()
            .items_center()
            .justify_center()
            .w(ui_px(width))
            .h(ui_px(height))
            .rounded_full()
            .border_1()
            .border_color(self.p.outline.opacity(0.72))
            .bg(self.p.deep)
            .text_size(ui_px(height * 0.51))
            .line_height(ui_px(height * 0.7))
            .text_color(self.p.text)
            .font_weight(FontWeight::SEMIBOLD)
    }

    pub fn stick(self, right: bool) -> Div {
        self.stick_at(right, SIZE)
    }

    pub fn stick_at(self, right: bool, size: f32) -> Div {
        self.cap(size, size)
            .relative()
            .text_size(ui_px(size * 0.37))
            .child(mask(STICK, self.p.text, size - 2.).absolute())
            .child(if right { "R" } else { "L" })
    }

    pub fn stick_press(self, right: bool) -> Div {
        let label = match (self.layout, right) {
            (Layout::Xbox | Layout::Auto | Layout::Nintendo, true) => "RS",
            (Layout::Xbox | Layout::Auto | Layout::Nintendo, false) => "LS",
            (_, true) => "R3",
            (_, false) => "L3",
        };
        self.cap(SIZE, SIZE)
            .child(self.cap(18., 18.).bg(self.p.raised).child(label))
    }

    pub fn view(self) -> Div {
        let data = match self.layout {
            Layout::PlayStation => SHARE,
            Layout::Nintendo => MINUS,
            _ => VIEW,
        };
        self.system(data)
    }

    pub fn menu(self) -> Div {
        match self.layout {
            Layout::Nintendo => self.system(PLUS),
            Layout::Vex => self.cap(34., 20.).child("VEX"),
            _ => self.system(MENU),
        }
    }

    fn system(self, data: &'static [u8]) -> Div {
        let cap = if self.layout == Layout::Nintendo {
            self.cap(SIZE, SIZE)
        } else {
            self.cap(32., 19.)
        };
        cap.child(mask(data, self.p.text, 18.))
    }

    pub fn dpad(self) -> Div {
        self.dpad_at(SIZE)
    }

    pub fn dpad_at(self, size: f32) -> Div {
        div()
            .relative()
            .flex_none()
            .size(ui_px(size))
            .child(mask(CROSS, self.p.deep, size).absolute())
            .child(mask(PAD, self.p.muted, size).absolute())
    }

    pub fn glyph(self, action: PadButton) -> Div {
        self.physical(self.bindings.button(action))
    }

    pub fn physical(self, button: PadButton) -> Div {
        self.physical_at(button, SIZE)
    }

    pub fn physical_at(self, button: PadButton, size: f32) -> Div {
        use PadButton::*;
        let label = self.label(button);
        let p = self.p;
        match button {
            South | East | West | North => {
                let color = match self.layout {
                    Layout::Auto | Layout::Xbox => {
                        [p.pad_a, p.pad_b, p.pad_x, p.pad_y][button as usize]
                    }
                    Layout::PlayStation => {
                        [p.pad_x, p.pad_b, p.pad_square, p.pad_triangle][button as usize]
                    }
                    _ => p.text,
                };
                self.cap(size, size)
                    .child(mask(face(label), color, size - 2.))
            }
            LeftBumper | RightBumper | LeftTrigger | RightTrigger => self
                .cap(size * 1.4, size * 0.84)
                .when(matches!(button, LeftTrigger | RightTrigger), |el| {
                    el.rounded_b_sm()
                })
                .child(label),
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
