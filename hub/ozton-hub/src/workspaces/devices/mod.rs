//! Device capabilities grouped by the task they serve.
mod array;
mod category {
    use gpui::*;

    use crate::{shell::Hub, theme::Palette};

    #[derive(Clone, Copy, Default, PartialEq, Eq)]
    pub(super) enum DeviceCategory {
        #[default]
        Connections,
        Inputs,
        Tracking,
    }

    impl DeviceCategory {
        pub(super) const ALL: &'static [Self] = &[Self::Connections, Self::Inputs, Self::Tracking];

        pub(super) fn presentation(self) -> (&'static str, &'static str) {
            match self {
                Self::Connections => ("V5 Brain", "usb"),
                Self::Inputs => ("Gamepads", "controller"),
                Self::Tracking => ("iPhone", "phone"),
            }
        }

        pub(super) fn status(self, hub: &Hub, p: Palette) -> (String, Rgba) {
            match self {
                Self::Connections => {
                    let (label, color) = hub.brain_status(p);
                    (label.to_owned(), color)
                }
                Self::Inputs => match hub.model.gamepads.count() {
                    0 => ("On-screen controls".into(), p.muted),
                    1 => ("1 gamepad".into(), p.green),
                    n => (format!("{n} gamepads"), p.green),
                },
                Self::Tracking => {
                    let Some(listener) = hub.model.field.listener() else {
                        return ("Not connected".to_owned(), p.dim);
                    };
                    let phone_count = hub.model.field.companion_publisher_count();
                    if listener.address.ip().is_loopback() {
                        ("Local only".to_owned(), p.dim)
                    } else if phone_count == 0 {
                        if listener.connected_phone_count() > 0
                            || hub.model.field.companion_sync_status().1
                        {
                            ("Connected".into(), p.green)
                        } else {
                            ("Waiting for iPhone".into(), p.yellow)
                        }
                    } else if phone_count == 1 {
                        ("1 source active".to_owned(), p.green)
                    } else {
                        (format!("{phone_count} sources active"), p.green)
                    }
                }
            }
        }

        pub(super) fn render_detail(
            self,
            hub: &mut Hub,
            p: Palette,
            window: &mut Window,
            cx: &mut Context<Hub>,
        ) -> Div {
            match self {
                Self::Connections => hub.devices_v5_section(p, cx),
                Self::Inputs => hub.devices_controllers_section(p, cx),
                Self::Tracking => hub.devices_iphones_section(p, window, cx),
            }
        }
    }
}
mod controllers;
mod hardware {
    use gpui::{prelude::*, *};
    use ozton_v5::V5BrainSnapshot;

    use super::detail_row;
    use crate::theme::{ui_px, Palette};

    pub(super) fn brain_hardware_rows(snap: &V5BrainSnapshot, p: Palette) -> Vec<AnyElement> {
        let mut rows = Vec::new();
        for (label, value) in [
            (
                "Serial number",
                snap.serial_number.map(|serial| format!("{serial:#010X}")),
            ),
            ("CPU0", snap.cpu0_version.clone()),
            ("CPU1", snap.cpu1_version.clone()),
            ("Touch", snap.touch_version.clone()),
            (
                "Event log entries",
                snap.event_log_count.map(|count| count.to_string()),
            ),
        ] {
            if let Some(value) = value {
                rows.push(detail_row(label, value, p.text, p).into_any_element());
            }
        }
        if !snap.smart_devices.is_empty() {
            rows.push(
                div()
                    .pt_3()
                    .pb_1()
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.text)
                    .child("Smart Ports")
                    .into_any_element(),
            );
            rows.extend(snap.smart_devices.iter().map(|device| {
                let port = match device.port {
                    22 => "ADI".to_owned(),
                    23 => "BAT".to_owned(),
                    number => format!("Port {number}"),
                };
                detail_row(
                    port,
                    format!("{} · v{}", device.kind, device.version),
                    p.text,
                    p,
                )
                .into_any_element()
            }));
        }
        rows
    }
}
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
        .py_2()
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
