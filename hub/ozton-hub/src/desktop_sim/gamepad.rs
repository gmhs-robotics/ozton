//! Desktop HID input. Only translated V5 values cross the simulator boundary.
use gilrs::{Axis, Button, Gamepad, GamepadId, Gilrs, GilrsBuilder};
use ozton_sim_core::protocol::{btn, ControllerInput};

use crate::Form;

// SDL's V5 Game Pad layout, with the Linux evdev GUID (2888:0503, HID 1.11).
const V5_LINUX: &str = "03000000882800000305000011010000,V5 Game Pad,a:b0,b:b1,dpdown:h0.4,dpleft:h0.8,dpright:h0.2,dpup:h0.1,guide:b8,leftshoulder:b4,lefttrigger:b6,leftx:a0,lefty:a1,rightshoulder:b5,righttrigger:b7,rightx:a2,righty:a3,x:b2,y:b3,platform:Linux,";

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Binding<Id> {
    #[default]
    Automatic,
    Unbound,
    Gamepad(Id),
}

#[derive(Default)]
pub(crate) struct Gamepads {
    backend: Option<Result<Box<Gilrs>, String>>,
}

#[derive(Default)]
pub(crate) struct Bindings {
    bindings: [Binding<GamepadId>; 2],
    assigned: [Option<GamepadId>; 2],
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
                .map_err(|e| e.to_string())
        });
        if let Ok(pads) = backend {
            while pads.next_event().is_some() {}
        }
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
                0 => "No HID gamepads detected".into(),
                1 => "1 HID gamepad connected".into(),
                n => format!("{n} HID gamepads connected"),
            },
            Some(Err(error)) => format!("HID unavailable ({error})"),
            None => "Checking gamepads…".into(),
        }
    }
}

// Fallback HID mappings can expose phantom axes on keyboards.
fn supported(pad: &Gamepad<'_>) -> bool {
    (matches!(pad.mapping_source(), gilrs::MappingSource::SdlMappings)
        || matches!(pad.vendor_id(), Some(0x28de | 0x2888)))
        && pad.axis_code(Axis::LeftStickY).is_some()
        && pad.axis_code(Axis::RightStickX).is_some()
}

impl Bindings {
    fn resolve(&self, pads: &Gilrs) -> [Option<GamepadId>; 2] {
        assign(
            self.bindings,
            self.assigned,
            pads.gamepads()
                .filter(|(_, pad)| supported(pad))
                .map(|(id, _)| id),
        )
    }

    pub fn inputs(&mut self, devices: &Gamepads) -> [ControllerInput; 2] {
        let Some(Ok(pads)) = &devices.backend else {
            return [ControllerInput::idle(0), ControllerInput::idle(1)];
        };
        self.assigned = self.resolve(pads);
        std::array::from_fn(|slot| {
            let mut state = self.assigned[slot]
                .and_then(|id| pads.connected_gamepad(id))
                .map(read)
                .unwrap_or_else(|| ControllerInput::idle(slot as u8));
            state.id = slot as u8;
            state
        })
    }

    pub fn select(&mut self, slot: usize, binding: Binding<GamepadId>) {
        if self.bindings[slot] == binding {
            return;
        }
        self.bindings[slot] = binding;
        self.assigned[slot] = None;
        if matches!(binding, Binding::Gamepad(_)) && self.bindings[1 - slot] == binding {
            self.bindings[1 - slot] = Binding::Unbound;
            self.assigned[1 - slot] = None;
        }
    }

    pub fn label(&self, devices: &Gamepads, slot: usize) -> String {
        let binding = self.bindings[slot];
        let id = match binding {
            Binding::Automatic => devices
                .backend
                .as_ref()
                .and_then(|backend| backend.as_ref().ok())
                .and_then(|pads| self.resolve(pads)[slot]),
            Binding::Gamepad(id) => Some(id),
            Binding::Unbound => return unbound_label(slot).into(),
        };
        if let (Some(id), Some(Ok(pads))) = (id, &devices.backend) {
            if let Some(pad) = pads.connected_gamepad(id) {
                return format!("{} ({})", pad.name(), usize::from(id) + 1);
            }
            return "Disconnected".into();
        }
        "Automatic".into()
    }

    pub fn choices(
        &self,
        devices: &Gamepads,
        slot: usize,
    ) -> Vec<(Binding<GamepadId>, String, bool)> {
        let mut choices = vec![
            (Binding::Automatic, "Automatic".into()),
            (Binding::Unbound, unbound_label(slot).into()),
        ];
        if let Some(Ok(pads)) = &devices.backend {
            choices.extend(
                pads.gamepads()
                    .filter(|(_, pad)| supported(pad))
                    .map(|(id, pad)| {
                        (
                            Binding::Gamepad(id),
                            format!("{} ({})", pad.name(), usize::from(id) + 1),
                        )
                    }),
            );
        }
        choices
            .into_iter()
            .map(|(binding, name)| (binding, name, self.bindings[slot] == binding))
            .collect()
    }

    pub fn controls(&mut self, devices: &Gamepads, ui: &mut Form) {
        ui.weak(devices.status());
        for (slot, label) in ["Primary", "Partner"].into_iter().enumerate() {
            ui.scope(slot, |ui| {
                ui.row(|ui| {
                    ui.label(label);
                    ui.menu(self.label(devices, slot), |ui| {
                        for (binding, name, selected) in self.choices(devices, slot) {
                            if ui.action(true, selected, name) {
                                self.select(slot, binding);
                            }
                        }
                    });
                })
            });
        }
        ui.weak("Keyboard and virtual controls use the primary slot.");
    }
}

fn unbound_label(slot: usize) -> &'static str {
    if slot == 0 {
        "Keyboard / virtual"
    } else {
        "Unbound"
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
