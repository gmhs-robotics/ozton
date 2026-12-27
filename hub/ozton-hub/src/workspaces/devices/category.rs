use gpui::*;
use ozton_v5::ControllerLink;

use crate::{shell::Hub, theme::Palette};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum DeviceCategory {
    #[default]
    Brain,
    Controllers,
    IphoneSync,
}

impl DeviceCategory {
    pub(super) const ALL: &'static [Self] = &[Self::Brain, Self::Controllers, Self::IphoneSync];

    pub(super) fn presentation(self) -> (&'static str, &'static str) {
        match self {
            Self::Brain => ("V5 Brain", "brain"),
            Self::Controllers => ("Controllers", "controller"),
            Self::IphoneSync => ("iPhone Sync", "phone"),
        }
    }

    pub(super) fn status(self, hub: &Hub, p: Palette) -> (String, Rgba) {
        let v5 = &hub.model.v5;
        let snap = v5.snapshot.as_ref();
        match self {
            Self::Brain => {
                let brain_connected = v5.brain_device().is_some()
                    || snap.is_some_and(|s| {
                        matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless)
                    });
                if v5.paused_for_io {
                    ("Serial busy".to_owned(), p.yellow)
                } else if brain_connected {
                    let name = snap
                        .and_then(|s| s.brain_name.as_deref())
                        .filter(|n| !n.is_empty())
                        .unwrap_or("Connected");
                    (name.to_owned(), p.green)
                } else {
                    ("Not connected".to_owned(), p.dim)
                }
            }
            Self::Controllers => {
                let hid_count = hub.model.gamepads.count();
                let ctrl_connected = v5.controller_device().is_some()
                    || snap
                        .is_some_and(|s| s.radio_connected || s.controller_battery_pct.is_some());
                if hid_count == 1 {
                    ("1 HID gamepad".to_owned(), p.green)
                } else if hid_count > 1 {
                    (format!("{hid_count} HID gamepads"), p.green)
                } else if ctrl_connected {
                    ("V5 Controller detected".to_owned(), p.green)
                } else {
                    ("No controller".to_owned(), p.dim)
                }
            }
            Self::IphoneSync => {
                let listener_running = hub.model.field.listener().is_some();
                let phone_count = hub.model.field.publishers().len();
                if !listener_running {
                    ("Listener stopped".to_owned(), p.dim)
                } else if phone_count == 0 {
                    ("Listening · 0 iPhones".to_owned(), p.yellow)
                } else if phone_count == 1 {
                    ("1 iPhone active".to_owned(), p.green)
                } else {
                    (format!("{phone_count} iPhones active"), p.green)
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
            Self::Brain => hub.devices_v5_section(p, cx),
            Self::Controllers => hub.devices_controllers_section(p, cx),
            Self::IphoneSync => hub.devices_iphones_section(p, window, cx),
        }
    }
}
