//! Desktop HID input. Only translated V5 values cross the simulator boundary.
use eframe::egui as eg;
use gilrs::{Axis, Button, Gamepad, GamepadId, Gilrs, GilrsBuilder};
use ozton_sim_core::protocol::{btn, ControllerInput};

// SDL's V5 Game Pad layout, with the Linux evdev GUID (2888:0503, HID 1.11).
const V5_LINUX: &str = "03000000882800000305000011010000,V5 Game Pad,a:b0,b:b1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,dpup:h0.1,guide:b8,leftshoulder:b4,lefttrigger:b6,leftx:a0,lefty:a1,rightshoulder:b5,righttrigger:b7,rightx:a2,righty:a3,x:b2,y:b3,platform:Linux,";

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Binding<Id> {
    #[default]
    Automatic,
    Unbound,
    Gamepad(Id),
}

#[derive(Default)]
pub(super) struct Gamepads {
    backend: Option<Result<Box<Gilrs>, String>>,
    bindings: [Binding<GamepadId>; 2],
    assigned: [Option<GamepadId>; 2],
}

impl Gamepads {
    pub fn poll(&mut self) -> [ControllerInput; 2] {
        let backend = self.backend.get_or_insert_with(|| {
            GilrsBuilder::new()
                .add_mappings(V5_LINUX)
                .build()
                .map(Box::new)
                .map_err(|e| e.to_string())
        });
        let Ok(pads) = backend else {
            return [ControllerInput::idle(0), ControllerInput::idle(1)];
        };
        while pads.next_event().is_some() {}
        self.assigned = assign(
            self.bindings,
            self.assigned,
            pads.gamepads()
                .filter(|(_, pad)| {
                    // Fallback HID mappings can expose phantom axes on keyboards.
                    (matches!(pad.mapping_source(), gilrs::MappingSource::SdlMappings)
                        || matches!(pad.vendor_id(), Some(0x28de | 0x2888)))
                        && pad.axis_code(Axis::LeftStickY).is_some()
                        && pad.axis_code(Axis::RightStickX).is_some()
                })
                .map(|(id, _)| id),
        );
        std::array::from_fn(|slot| {
            let mut state = self.assigned[slot]
                .and_then(|id| pads.connected_gamepad(id))
                .map(read)
                .unwrap_or_else(|| ControllerInput::idle(slot as u8));
            state.id = slot as u8;
            state
        })
    }

    pub fn controls(&mut self, ui: &mut eg::Ui) {
        match &self.backend {
            Some(Ok(pads)) => {
                for (slot, label) in ["Primary controller", "Partner controller"]
                    .into_iter()
                    .enumerate()
                {
                    ui.horizontal(|ui| {
                        ui.label(label);
                        let binding = self.bindings[slot];
                        let pad = self.assigned[slot].and_then(|id| pads.connected_gamepad(id));
                        let name = pad.as_ref().map_or(
                            match binding {
                                Binding::Automatic => "Automatic",
                                Binding::Gamepad(_) => "Disconnected",
                                Binding::Unbound if slot == 0 => "Keyboard / virtual",
                                Binding::Unbound => "Unbound",
                            },
                            |pad| pad.name(),
                        );
                        eg::ComboBox::from_id_salt(("driver_pad", slot))
                            .selected_text(name)
                            .show_ui(ui, |ui| {
                                let binding = &mut self.bindings[slot];
                                ui.selectable_value(binding, Binding::Automatic, "Automatic");
                                ui.selectable_value(
                                    binding,
                                    Binding::Unbound,
                                    if slot == 0 {
                                        "Keyboard / virtual"
                                    } else {
                                        "Unbound"
                                    },
                                );
                                for (id, pad) in pads.gamepads() {
                                    ui.selectable_value(
                                        binding,
                                        Binding::Gamepad(id),
                                        format!("{} ({})", pad.name(), usize::from(id) + 1),
                                    );
                                }
                            });
                        if self.bindings[slot] != binding {
                            self.assigned[slot] = None;
                            if matches!(self.bindings[slot], Binding::Gamepad(_))
                                && self.bindings[slot] == self.bindings[1 - slot]
                            {
                                self.bindings[1 - slot] = Binding::Unbound;
                                self.assigned[1 - slot] = None;
                            }
                        }
                    });
                }
            }
            Some(Err(error)) => {
                ui.label(format!("Gamepad unavailable · {error}"));
            }
            None => {}
        }
        ui.small("Keyboard and virtual controls use the primary slot.");
    }
}

fn assign<Id: Copy + Eq>(
    bindings: [Binding<Id>; 2],
    previous: [Option<Id>; 2],
    mut available: impl Iterator<Item = Id>,
) -> [Option<Id>; 2] {
    let mut assigned = bindings.map(|binding| match binding {
        Binding::Gamepad(id) => Some(id),
        _ => None,
    });
    // Reserve established bindings before filling empty slots, so a reconnect
    // or a binding change never shifts a pad to the other controller.
    for (slot, binding) in bindings.into_iter().enumerate() {
        if binding == Binding::Automatic {
            assigned[slot] = previous[slot].filter(|id| !assigned.contains(&Some(*id)));
        }
    }
    for (slot, binding) in bindings.into_iter().enumerate() {
        if binding == Binding::Automatic && assigned[slot].is_none() {
            assigned[slot] = available.find(|id| !assigned.contains(&Some(*id)));
        }
    }
    assigned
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
    fn automatic_binding_preserves_other_slot() {
        use Binding::{Automatic, Gamepad, Unbound};
        let pads = || [1, 2, 3].into_iter();
        assert_eq!(
            assign([Automatic, Automatic], [None; 2], pads()),
            [Some(1), Some(2)]
        );
        assert_eq!(
            assign([Automatic, Automatic], [None, Some(1)], pads()),
            [Some(2), Some(1)]
        );
        assert_eq!(
            assign([Automatic, Gamepad(1)], [Some(1), Some(2)], pads()),
            [Some(2), Some(1)]
        );
        assert_eq!(
            assign([Unbound, Automatic], [Some(1), Some(2)], [1].into_iter()),
            [None, Some(2)]
        );
    }

    #[test]
    fn v5_axes_center_and_saturate() {
        assert_eq!(
            [-1.1, -1.0, -0.04, 0.0, 0.08, 1.0].map(axis),
            [-127, -127, 0, 0, 0, 127]
        );
    }
}
