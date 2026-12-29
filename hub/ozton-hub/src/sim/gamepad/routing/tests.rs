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
