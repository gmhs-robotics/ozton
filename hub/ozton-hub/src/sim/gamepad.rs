//! Desktop HID input. Only translated V5 values cross the simulator boundary.
use gilrs::{Axis, Button, Gamepad, GamepadId, Gilrs, GilrsBuilder};
use ozton_simulator::protocol::{btn, ControllerInput};

// SDL's V5 Game Pad layout, with the Linux evdev GUID (2888:0503, HID 1.11).
const V5_LINUX: &str = "03000000882800000305000011010000,V5 Game Pad,a:b0,b:b1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,dpup:h0.1,guide:b8,leftshoulder:b4,lefttrigger:b6,leftx:a0,lefty:a1,rightshoulder:b5,righttrigger:b7,rightx:a2,righty:a3,x:b2,y:b3,platform:Linux,";

mod navigation {
    //! Hub device selection is independent of firmware slot assignment.
    use super::{buttons, read, supported, Button, ControllerInput, GamepadId, Gamepads};

    impl Gamepads {
        pub(super) fn available(&self, id: GamepadId) -> bool {
            self.device(id).is_some_and(|pad| supported(&pad))
        }

        pub fn prefer(&mut self, id: Option<GamepadId>) {
            self.preferred = id.filter(|&id| self.available(id));
        }

        pub fn navigator(&self, assigned: Option<GamepadId>) -> Option<GamepadId> {
            self.preferred
                .filter(|&id| self.available(id))
                .or(assigned)
                .or_else(|| {
                    self.backend
                        .as_ref()?
                        .as_ref()
                        .ok()?
                        .gamepads()
                        .find(|(_, pad)| supported(pad))
                        .map(|(id, _)| id)
                })
        }

        pub fn navigation_choices(&self) -> Vec<(Option<GamepadId>, String, bool)> {
            let mut options = vec![(None, "Automatic".into(), self.preferred.is_none())];
            if let Some(Ok(pads)) = &self.backend {
                options.extend(pads.gamepads().filter(|(_, pad)| supported(pad)).map(
                    |(id, pad)| {
                        (
                            Some(id),
                            format!("{} ({})", pad.name(), usize::from(id) + 1),
                            self.preferred == Some(id),
                        )
                    },
                ));
            }
            options
        }

        pub fn navigation_label(&self, active: Option<GamepadId>) -> String {
            let Some(id) = active else {
                return "No gamepad connected".into();
            };
            let Some(pad) = self.device(id) else {
                return "Disconnected".into();
            };
            let mode = match self.preferred {
                None => "Automatic · ",
                Some(preferred) if preferred != id => "Fallback · ",
                _ => "",
            };
            format!("{mode}{} ({})", pad.name(), usize::from(id) + 1)
        }

        /// Preserve taps that start and end between render frames. Only the
        /// navigation layer consumes these edges. Driving reads live levels.
        pub fn sample(&self, id: GamepadId) -> Option<(ControllerInput, u16, [bool; 3])> {
            let pad = self.device(id)?;
            let tapped = |key| self.pressed.contains(&(id, key));
            let extra = [Button::LeftThumb, Button::RightThumb, Button::Select]
                .map(|key| pad.is_pressed(key) || tapped(key));
            Some((read(pad), buttons(tapped), extra))
        }
    }
}
mod routing;
pub(crate) use routing::{Binding, Bindings};

#[derive(Default)]
pub(crate) struct Gamepads {
    pub menu_pressed: Option<GamepadId>,
    preferred: Option<GamepadId>,
    pressed: Vec<(GamepadId, Button)>,
    backend: Option<Result<Box<Gilrs>, Box<gilrs::Error>>>,
}

impl Gamepads {
    pub fn refresh(&mut self) {
        // Preserve Gilrs IDs and slot assignments across hotplug events.
        if matches!(self.backend, Some(Err(_))) {
            self.backend = None;
        }
        self.poll();
    }

    pub fn poll(&mut self) {
        let backend = self.backend.get_or_insert_with(|| {
            GilrsBuilder::new()
                .add_mappings(V5_LINUX)
                .build()
                .map(Box::new)
                .map_err(Box::new)
        });
        self.pressed.clear();
        self.menu_pressed = None;
        if let Ok(pads) = backend {
            while let Some(event) = pads.next_event() {
                if let gilrs::EventType::ButtonPressed(button, _) = event.event {
                    self.pressed.push((event.id, button));
                }
                // Menu is separate from the twelve V5 buttons forwarded to firmware.
                if matches!(
                    event.event,
                    gilrs::EventType::ButtonPressed(Button::Start, _)
                ) || (matches!(
                    event.event,
                    gilrs::EventType::ButtonPressed(Button::Mode, _)
                ) && pads.gamepad(event.id).vendor_id() == Some(0x2888))
                {
                    self.menu_pressed = Some(event.id);
                }
            }
        }
    }

    pub fn device(&self, id: GamepadId) -> Option<Gamepad<'_>> {
        self.backend.as_ref()?.as_ref().ok()?.connected_gamepad(id)
    }

    pub fn count(&self) -> usize {
        match &self.backend {
            Some(Ok(pads)) => pads.gamepads().filter(|(_, pad)| supported(pad)).count(),
            _ => 0,
        }
    }

    pub fn status(&self) -> String {
        match &self.backend {
            Some(Ok(_)) => match self.count() {
                0 => "No gamepads detected".into(),
                1 => "1 gamepad connected".into(),
                n => format!("{n} gamepads connected"),
            },
            Some(Err(error)) => format!("Input unavailable ({error})"),
            None => "Checking gamepads…".into(),
        }
    }
}

// Steam Input can expose a virtual gamepad with only the driver mapping.
// Require real face buttons on those devices to exclude keyboard HID axes.
fn supported(pad: &Gamepad<'_>) -> bool {
    (matches!(pad.mapping_source(), gilrs::MappingSource::SdlMappings)
        || [Button::South, Button::North, Button::West]
            .iter()
            .all(|&key| pad.button_code(key).is_some()))
        && pad.axis_code(Axis::LeftStickY).is_some()
        && pad.axis_code(Axis::RightStickX).is_some()
}

fn axis(value: f32) -> i8 {
    const DEAD_ZONE: f32 = 0.08;
    let travel = ((value.abs() - DEAD_ZONE) / (1.0 - DEAD_ZONE)).clamp(0.0, 1.0);
    (value.signum() * travel * 127.0).round() as i8
}

fn buttons(mut pressed: impl FnMut(Button) -> bool) -> u16 {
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
        if pressed(key) {
            buttons |= mask;
        }
    }
    buttons
}

fn read(pad: Gamepad<'_>) -> ControllerInput {
    ControllerInput {
        left_x: axis(pad.value(Axis::LeftStickX)),
        left_y: axis(pad.value(Axis::LeftStickY)),
        right_x: axis(pad.value(Axis::RightStickX)),
        right_y: axis(pad.value(Axis::RightStickY)),
        buttons: buttons(|key| pad.is_pressed(key)),
        ..ControllerInput::default()
    }
}
