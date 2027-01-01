//! Resolve controller slots independently from the device transport.
use super::{read, supported, ControllerInput, GamepadId, Gamepads, Gilrs};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Binding<Id> {
    #[default]
    Automatic,
    Unbound,
    Screen,
    Gamepad(Id),
}

#[derive(Default)]
pub(crate) struct Bindings {
    bindings: [Binding<GamepadId>; 2],
    assigned: [Option<GamepadId>; 2],
    armed: [bool; 2],
}
impl Bindings {
    fn resolve(&self, pads: &Gilrs) -> [Option<GamepadId>; 2] {
        assign(self.bindings, self.assigned, || {
            pads.gamepads()
                .filter(|(_, pad)| supported(pad))
                .map(|(id, _)| id)
        })
    }

    pub fn navigator(&self, devices: &Gamepads) -> Option<GamepadId> {
        let pads = devices.backend.as_ref()?.as_ref().ok()?;
        self.resolve(pads)
            .into_iter()
            .flatten()
            .find(|id| devices.available(*id))
    }

    pub fn inputs(
        &mut self,
        devices: &Gamepads,
        screen: ControllerInput,
        enabled: bool,
    ) -> [ControllerInput; 2] {
        let pads = devices.backend.as_ref().and_then(|r| r.as_ref().ok());
        let previous = self.assigned;
        self.assigned = pads.map(|pads| self.resolve(pads)).unwrap_or_default();
        std::array::from_fn(|slot| {
            let mut input = self.assigned[slot]
                .and_then(|id| pads?.connected_gamepad(id))
                .map(read)
                .unwrap_or(ControllerInput {
                    connected: false,
                    ..Default::default()
                });
            if self.screen_slot() == Some(slot) {
                input = combine(input, screen);
            }
            input.id = slot as u8;
            if previous[slot] != self.assigned[slot] {
                self.armed[slot] = false;
            }
            gate(&mut self.armed[slot], enabled, input)
        })
    }

    fn slot(&self, source: Binding<GamepadId>) -> Option<usize> {
        self.bindings
            .iter()
            .position(|b| *b == source)
            .or_else(|| (self.bindings[0] == Binding::Automatic).then_some(0))
    }

    pub fn screen_slot(&self) -> Option<usize> {
        self.slot(Binding::Screen)
    }

    pub fn select(&mut self, slot: usize, binding: Binding<GamepadId>) {
        if slot > 1 || self.bindings[slot] == binding {
            return;
        }
        self.armed = [false; 2];
        self.bindings[slot] = binding;
        self.assigned[slot] = None;
        if !matches!(binding, Binding::Automatic | Binding::Unbound)
            && self.bindings[1 - slot] == binding
        {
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
            Binding::Screen => return "On-screen controls".into(),
            Binding::Unbound => return "Unbound".into(),
        };
        if let (Some(id), Some(Ok(pads))) = (id, &devices.backend) {
            if let Some(pad) = pads.connected_gamepad(id) {
                return format!("{} ({})", pad.name(), usize::from(id) + 1);
            }
            return "Disconnected".into();
        }
        if self.screen_slot() == Some(slot) {
            "On-screen controls"
        } else {
            "Waiting for gamepad"
        }
        .into()
    }

    pub fn choices(
        &self,
        devices: &Gamepads,
        slot: usize,
    ) -> Vec<(Binding<GamepadId>, String, bool)> {
        let mut choices = vec![
            (Binding::Automatic, "Automatic".into()),
            (Binding::Screen, "On-screen controls".into()),
            (Binding::Unbound, "Unbound".into()),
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
}

fn assign<Id: Copy + Eq, I: Iterator<Item = Id>>(
    bindings: [Binding<Id>; 2],
    previous: [Option<Id>; 2],
    available: impl Fn() -> I,
) -> [Option<Id>; 2] {
    let mut assigned = bindings.map(|binding| match binding {
        Binding::Gamepad(id) => Some(id),
        _ => None,
    });
    // Reserve established bindings before filling empty slots, so a reconnect
    // or a binding change never shifts a pad to the other controller.
    for (slot, binding) in bindings.into_iter().enumerate() {
        if binding == Binding::Automatic {
            assigned[slot] = previous[slot]
                .filter(|id| available().any(|pad| pad == *id) && !assigned.contains(&Some(*id)));
        }
    }
    for (slot, binding) in bindings.into_iter().enumerate() {
        if binding == Binding::Automatic && assigned[slot].is_none() {
            assigned[slot] = available().find(|id| !assigned.contains(&Some(*id)));
        }
    }
    assigned
}

/// A held button or stick must not follow a device into
/// a new session. Each slot releases independently during a handoff.
fn gate(armed: &mut bool, enabled: bool, input: ControllerInput) -> ControllerInput {
    *armed = enabled && input.connected && (*armed || input == input.released());
    if *armed {
        input
    } else {
        input.released()
    }
}

fn combine(base: ControllerInput, ui: ControllerInput) -> ControllerInput {
    let pick = |a: i8, b: i8| if b != 0 { b } else { a };
    ControllerInput {
        id: 0,
        connected: base.connected || ui.connected,
        left_x: pick(base.left_x, ui.left_x),
        left_y: pick(base.left_y, ui.left_y),
        right_x: pick(base.right_x, ui.right_x),
        right_y: pick(base.right_y, ui.right_y),
        buttons: base.buttons | ui.buttons,
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn held_input_cannot_follow_focus_or_reconnection() {
        use super::{gate, ControllerInput};
        let mut armed = false;
        let held = ControllerInput {
            id: 1,
            left_y: 90,
            buttons: 2,
            ..Default::default()
        };
        let idle = held.released();
        assert_eq!(gate(&mut armed, true, held), idle);
        assert_eq!(gate(&mut armed, true, idle), idle);
        assert_eq!(gate(&mut armed, true, held), held);
        assert_eq!(gate(&mut armed, false, held), idle);
        assert_eq!(gate(&mut armed, true, held), idle);
        gate(&mut armed, true, idle);
        gate(&mut armed, true, ControllerInput::idle(1));
        assert_eq!(gate(&mut armed, true, held), idle);
    }

    use super::{assign, Binding::*};

    #[test]
    fn reconnect_keeps_the_other_slot_and_respects_explicit_reservations() {
        let before = [Some(1), Some(2)];
        let now = || [2, 3].into_iter();
        assert_eq!(assign([Automatic; 2], before, now), [Some(3), Some(2)]);
        assert_eq!(assign([Gamepad(1), Automatic], before, now), before);
        assert_eq!(
            assign([Automatic, Gamepad(3)], before, now),
            [Some(2), Some(3)]
        );
        assert_eq!(assign([Screen, Automatic], before, now), [None, Some(2)]);
    }

    #[test]
    fn screen_controls_route_without_keyboard_source() {
        use super::{Bindings, ControllerInput, Gamepads};

        let devices = Gamepads::default();
        let mut bindings = Bindings::default();
        assert_eq!(bindings.label(&devices, 0), "On-screen controls");
        assert_eq!(bindings.label(&devices, 1), "Waiting for gamepad");
        assert!(bindings
            .choices(&devices, 0)
            .iter()
            .all(|(_, name, _)| name != "Keyboard"));

        let idle = ControllerInput::default();
        let out = bindings.inputs(&devices, idle, true);
        assert!(out[0].connected);
        assert!(!out[1].connected);

        bindings.select(1, Screen);
        assert_eq!(bindings.screen_slot(), Some(1));
        assert_eq!(bindings.label(&devices, 0), "Waiting for gamepad");
        assert_eq!(bindings.label(&devices, 1), "On-screen controls");
        let out = bindings.inputs(&devices, idle, true);
        assert!(!out[0].connected);
        assert!(out[1].connected);
    }
}
