use super::*;

#[test]
fn device_prompts_use_usb_identity_then_name() {
    assert_eq!(Layout::detect(Some(0x2888), "Game Pad"), Layout::Vex);
    assert_eq!(
        Layout::detect(Some(0x054c), "Wireless Controller"),
        Layout::PlayStation
    );
    assert_eq!(Layout::detect(None, "DualSense"), Layout::PlayStation);
    assert_eq!(Layout::detect(None, "Steam Deck"), Layout::Deck);
    assert_eq!(Layout::detect(Some(0x057e), ""), Layout::Nintendo);
    assert_eq!(Layout::detect(None, "XInput"), Layout::Xbox);
    assert_eq!(
        Layout::detect(Some(0x045e), "Wireless Controller"),
        Layout::Xbox
    );
    assert_eq!(Layout::detect(None, "Game Pad"), Layout::Auto);
}

#[test]
fn every_swap_preserves_actions_and_direction_chords() {
    for first in PadButton::ALL {
        for second in PadButton::ALL {
            let mut bindings = Bindings::default();
            bindings.swap(first, second);
            for action in PadButton::ALL {
                let held = bindings.button(action).mask() | btn::LEFT;
                assert_eq!(bindings.translate(held), action.mask() | btn::LEFT);
            }
            assert_eq!(bindings.button(first), second);
            assert_eq!(bindings.button(second), first);
        }
    }
}

#[test]
fn layouts_and_bindings_round_trip_without_changing_old_defaults() {
    let mut prefs: ControllerSettings = serde_json::from_str("{}").unwrap();
    assert_eq!(prefs, ControllerSettings::default());
    prefs.set_layout(Layout::Xbox, Layout::PlayStation);
    prefs.bindings.swap(PadButton::East, PadButton::South);
    let json = serde_json::to_string(&prefs).unwrap();
    assert_eq!(
        serde_json::from_str::<ControllerSettings>(&json).unwrap(),
        prefs
    );
    let duplicate = json.replace("South", "East");
    let repaired: ControllerSettings = serde_json::from_str(&duplicate).unwrap();
    assert_eq!(repaired.bindings, Bindings::default());
}

#[test]
fn a_saved_switch_layout_does_not_override_a_detected_xbox_pad() {
    let mut prefs: ControllerSettings = serde_json::from_str(r#"{"layout":"Nintendo"}"#).unwrap();
    assert_eq!(prefs.prompt_layout(Layout::Auto), Layout::Nintendo);
    assert_eq!(prefs.prompt_layout(Layout::Xbox), Layout::Xbox);
    prefs.set_layout(Layout::Nintendo, Layout::PlayStation);
    assert_eq!(prefs.prompt_layout(Layout::Nintendo), Layout::PlayStation);
    assert_eq!(prefs.prompt_layout(Layout::Xbox), Layout::Xbox);
    prefs.set_layout(Layout::Nintendo, Layout::Auto);
    assert_eq!(prefs.prompt_layout(Layout::Nintendo), Layout::Nintendo);
}
