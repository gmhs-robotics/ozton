//! Desktop HID input. Only translated V5 values cross the simulator boundary.
use eframe::egui as eg;
use gilrs::{Axis, Button, Gamepad, GamepadId, Gilrs, GilrsBuilder};
use ozton_sim_core::protocol::{btn, ControllerInput};

// SDL's V5 Game Pad layout, with the Linux evdev GUID (2888:0503, HID 1.11).
const V5_LINUX: &str = "03000000882800000305000011010000,V5 Game Pad,a:b0,b:b1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,dpup:h0.1,guide:b8,leftshoulder:b4,lefttrigger:b6,leftx:a0,lefty:a1,rightshoulder:b5,righttrigger:b7,rightx:a2,righty:a3,x:b2,y:b3,platform:Linux,";

#[derive(Default)]
pub(super) struct Gamepads {
    backend: Option<Result<Box<Gilrs>, String>>,
    selected: Option<GamepadId>,
    automatic: bool,
}

impl Gamepads {
    pub fn poll(&mut self) -> ControllerInput {
        let backend = self.backend.get_or_insert_with(|| {
            self.automatic = true;
            GilrsBuilder::new()
                .add_mappings(V5_LINUX)
                .build()
                .map(Box::new)
                .map_err(|e| e.to_string())
        });
        let Ok(pads) = backend else {
            return ControllerInput::default();
        };
        while pads.next_event().is_some() {}
        if self.automatic {
            // Driver fallback mappings can expose phantom axes on keyboards.
            // Unrecognized devices are still available in the manual picker.
            self.selected = pads
                .gamepads()
                .find(|(_, pad)| {
                    (matches!(pad.mapping_source(), gilrs::MappingSource::SdlMappings)
                        || matches!(pad.vendor_id(), Some(0x28de | 0x2888)))
                        && pad.axis_code(Axis::LeftStickY).is_some()
                        && pad.axis_code(Axis::RightStickX).is_some()
                })
                .map(|(id, _)| id);
            if self.selected.is_some() {
                self.automatic = false;
            }
        }
        self.selected
            .and_then(|id| pads.connected_gamepad(id))
            .map(read)
            .unwrap_or_default()
    }

    pub fn controls(&mut self, ui: &mut eg::Ui) {
        match &self.backend {
            Some(Ok(pads)) => {
                let pad = self.selected.and_then(|id| pads.connected_gamepad(id));
                let label = pad.as_ref().map_or("Keyboard / virtual", |p| p.name());
                eg::ComboBox::from_id_salt("driver_pad")
                    .selected_text(label)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_value(&mut self.selected, None, "Keyboard / virtual")
                            .clicked()
                        {
                            self.automatic = false;
                        }
                        for (id, pad) in pads.gamepads() {
                            if ui
                                .selectable_value(&mut self.selected, Some(id), pad.name())
                                .clicked()
                            {
                                self.automatic = false;
                            }
                        }
                    });
                if pad.is_none() {
                    ui.small("Connect a V5 controller by USB or select Gamepad in Steam Input.");
                }
            }
            Some(Err(error)) => {
                ui.label(format!("Gamepad unavailable · {error}"));
            }
            None => {}
        }
        ui.small("Arcade drive · Left stick or W/S to move · Right stick or arrow keys to turn");
    }
}

fn axis(value: f32) -> i8 {
    const DEAD_ZONE: f32 = 0.08;
    let travel = ((value.abs() - DEAD_ZONE) / (1.0 - DEAD_ZONE)).clamp(0.0, 1.0);
    (value.signum() * travel * 127.0).round() as i8
}

fn read(pad: Gamepad<'_>) -> ControllerInput {
    let mut buttons = 0;
    for (key, mask) in [
        (Button::South, btn::A),
        (Button::East, btn::B),
        (Button::West, btn::X),
        (Button::North, btn::Y),
        (Button::LeftTrigger, btn::L1),
        (Button::LeftTrigger2, btn::L2),
        (Button::RightTrigger, btn::R1),
        (Button::RightTrigger2, btn::R2),
        (Button::DPadUp, btn::UP),
        (Button::DPadDown, btn::DOWN),
        (Button::DPadLeft, btn::LEFT),
        (Button::DPadRight, btn::RIGHT),
    ] {
        if pad.is_pressed(key) {
            buttons |= mask;
        }
    }
    ControllerInput {
        left_x: axis(pad.value(Axis::LeftStickX)),
        left_y: axis(pad.value(Axis::LeftStickY)),
        right_x: axis(pad.value(Axis::RightStickX)),
        right_y: axis(pad.value(Axis::RightStickY)),
        buttons,
        ..ControllerInput::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v5_axes_center_and_saturate() {
        assert_eq!(
            [-1.1, -1.0, -0.04, 0.0, 0.08, 1.0].map(axis),
            [-127, -127, 0, 0, 0, 127]
        );
    }
}
