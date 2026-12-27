use super::*;

#[test]
fn routes_keyboard_and_screen_once_even_without_hid() {
    let mut routes = Bindings::default();
    let pads = Gamepads::default();
    let keyboard = ControllerInput {
        left_y: 100,
        ..Default::default()
    };
    let screen = ControllerInput {
        buttons: 1,
        ..Default::default()
    };
    let sample = |routes: &mut Bindings| routes.inputs(&pads, keyboard, screen);
    let [first, second] = sample(&mut routes);
    assert_eq!((first.left_y, first.buttons), (100, 1));
    assert!(!second.connected);
    routes.select(1, Binding::Keyboard);
    let [first, second] = sample(&mut routes);
    assert_eq!((first.left_y, first.buttons), (0, 1));
    assert_eq!((second.left_y, second.buttons, second.id), (100, 0, 1));
    routes.select(1, Binding::Screen);
    routes.select(0, Binding::Unbound);
    let [first, second] = sample(&mut routes);
    assert!(!first.connected);
    assert_eq!((second.id, second.buttons), (1, 1));
    routes.select(0, Binding::Screen);
    assert!(!sample(&mut routes)[1].connected);
}

#[test]
fn gamepads_stay_in_their_slots_across_reordering() {
    let auto = [Binding::Automatic; 2];
    let slots = assign(auto, [None; 2], [10, 20].into_iter());
    assert_eq!(assign(auto, slots, [20, 10].into_iter()), slots);
    assert_eq!(assign(auto, slots, [20].into_iter()), slots);
    let manual = [Binding::Automatic, Binding::Gamepad(10)];
    assert_eq!(
        assign(manual, slots, [10, 20].into_iter()),
        [Some(20), Some(10)]
    );
}
