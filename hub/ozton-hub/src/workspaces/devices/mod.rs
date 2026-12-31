//! Device capabilities grouped by the task they serve.
mod array;
mod category;
mod controllers;
mod hardware;
mod iphones;
mod listener_setup;
mod navigation;
mod pairing;
mod v5;

use gpui::*;
use gpui_component::input::InputState;

use crate::{
    companion,
    theme::{mono_font, ui_px, Palette},
};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum PairingPanel {
    #[default]
    Closed,
    Scan,
    Manual,
    Forget,
}

#[derive(Default)]
pub(crate) struct DevicesState {
    category: category::DeviceCategory,
    pub(crate) selected_cameras: Vec<String>,

    pub(crate) pairing: PairingPanel,
    pub(crate) address_input: Option<Entity<InputState>>,
}

impl DevicesState {
    pub(crate) fn is_selected(&self, publisher: &str) -> bool {
        self.selected_cameras.iter().any(|id| id == publisher)
    }

    pub(crate) fn toggle_camera(&mut self, publisher: &str) {
        if let Some(idx) = self.selected_cameras.iter().position(|id| id == publisher) {
            self.selected_cameras.remove(idx);
        } else if self.selected_cameras.len() < companion::MAX_CAMERAS {
            self.selected_cameras.push(publisher.to_owned());
        }
    }
}

pub(super) fn status_pill(label: impl Into<String>, color: Rgba, p: Palette) -> Div {
    div()
        .flex()
        .flex_none()
        .items_center()
        .gap_1p5()
        .px_2()
        .py_0p5()
        .rounded_full()
        .bg(p.bg)
        .border_1()
        .border_color(color.opacity(0.45))
        .text_size(ui_px(11.5))
        .font_weight(FontWeight::MEDIUM)
        .text_color(color)
        .child(div().size(ui_px(6.)).rounded_full().bg(color))
        .child(label.into())
}

pub(super) fn detail_row(
    label: impl Into<SharedString>,
    value: String,
    color: Rgba,
    p: Palette,
) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_4()
        .px_4()
        .py_2p5()
        .text_size(ui_px(12.5))
        .child(div().text_color(p.dim).child(label.into()))
        .child(
            div()
                .font_family(mono_font())
                .text_color(color)
                .truncate()
                .child(value),
        )
}

pub(crate) fn brain_link_label(link: ozton_v5::ControllerLink) -> Option<&'static str> {
    use ozton_v5::ControllerLink;
    match link {
        ControllerLink::DirectBrain => Some("Direct USB"),
        ControllerLink::Tethered => Some("Via tethered V5 Controller"),
        ControllerLink::Wireless => Some("Via wireless V5 Controller"),
        _ => None,
    }
}
