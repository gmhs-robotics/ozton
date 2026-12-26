use gpui::{Keystroke, Modifiers};

use super::*;

fn stroke(
    key: &str,
    control: bool,
    shift: bool,
    alt: bool,
    platform: bool,
    key_char: Option<&str>,
) -> Keystroke {
    Keystroke {
        modifiers: Modifiers {
            control,
            alt,
            shift,
            platform,
            function: false,
        },
        key: key.to_owned(),
        key_char: key_char.map(str::to_owned),
    }
}

#[test]
fn parses_and_formats_key_combos() {
    let cases = [
        ("Ctrl+,", "Ctrl+,"),
        ("F1", "F1"),
        ("Ctrl+Shift+B", "Ctrl+Shift+B"),
        ("Ctrl+`", "Ctrl+`"),
        ("Ctrl+=", "Ctrl+="),
        ("Ctrl++", "Ctrl++"),
        ("Ctrl+-", "Ctrl+-"),
        ("Ctrl+0", "Ctrl+0"),
        ("Space", "Space"),
        ("Shift+A", "Shift+A"),
        ("Delete", "Delete"),
        ("Alt+Home", "Alt+Home"),
        ("+", "+"),
    ];
    for (raw, expected) in cases {
        let combo = KeyCombo::parse(raw).unwrap_or_else(|e| panic!("failed to parse {raw}: {e}"));
        let display = combo.display_string();
        assert_eq!(display, expected, "raw={raw}");
        // Ensure KbdGroup::from_shortcut tokenizes cleanly without empty tokens.
        let tokens = crate::ui::parse_shortcut(&display);
        assert!(!tokens.is_empty(), "empty tokens for {expected}");
    }

    assert!(KeyCombo::parse("").is_err());
    assert!(KeyCombo::parse("Ctrl").is_err());
    assert!(KeyCombo::parse("Ctrl+Shift").is_err());
    assert!(KeyCombo::parse("Foo+A").is_err());
}

#[test]
fn matches_zoom_plus_equals_and_minus_underscore_equivalents() {
    let zoom_in = ShortcutAction::UiZoomIn.default_combo();
    assert!(zoom_in.matches(&stroke("=", true, false, false, false, Some("="))));
    assert!(zoom_in.matches(&stroke("+", true, false, false, false, Some("+"))));
    assert!(zoom_in.matches(&stroke("+", true, true, false, false, Some("+"))));
    assert!(zoom_in.matches(&stroke("=", true, true, false, false, Some("+"))));
    assert!(zoom_in.matches(&stroke("=", false, false, false, true, Some("="))));
    assert!(!zoom_in.matches(&stroke("=", false, false, false, false, Some("="))));
    assert!(!zoom_in.matches(&stroke("-", true, false, false, false, Some("-"))));

    let zoom_out = ShortcutAction::UiZoomOut.default_combo();
    assert!(zoom_out.matches(&stroke("-", true, false, false, false, Some("-"))));
    assert!(zoom_out.matches(&stroke("_", true, true, false, false, Some("_"))));
    assert!(zoom_out.matches(&stroke("-", true, true, false, false, Some("_"))));
    assert!(zoom_out.matches(&stroke("-", false, false, false, true, Some("-"))));
    assert!(!zoom_out.matches(&stroke("-", false, false, false, false, Some("-"))));

    let zoom_reset = ShortcutAction::UiZoomReset.default_combo();
    assert!(zoom_reset.matches(&stroke("0", true, false, false, false, Some("0"))));
    assert!(zoom_reset.matches(&stroke("0", false, false, false, true, Some("0"))));
    assert!(!zoom_reset.matches(&stroke("0", false, false, false, false, Some("0"))));
    assert!(!zoom_reset.matches(&stroke("0", true, true, false, false, Some(")"))));
}

#[test]
fn captures_live_keystrokes_and_ignores_modifiers_and_escape() {
    assert_eq!(
        KeyCombo::from_keystroke(&stroke("shift", false, true, false, false, None)),
        None
    );
    assert_eq!(
        KeyCombo::from_keystroke(&stroke("escape", false, false, false, false, None)),
        None
    );

    let ctrl_plus =
        KeyCombo::from_keystroke(&stroke("+", true, true, false, false, Some("+"))).unwrap();
    assert_eq!(ctrl_plus.display_string(), "Ctrl++");
    assert!(ctrl_plus.matches(&stroke("=", true, false, false, false, Some("="))));

    let ctrl_underscore =
        KeyCombo::from_keystroke(&stroke("_", true, true, false, false, Some("_"))).unwrap();
    assert_eq!(ctrl_underscore.display_string(), "Ctrl+-");

    let shift_a =
        KeyCombo::from_keystroke(&stroke("a", false, true, false, false, Some("A"))).unwrap();
    assert_eq!(shift_a.display_string(), "Shift+A");
}

#[test]
fn defaults_are_unique_and_conflicts_and_reassignment_work() {
    let mut kb = Keybindings::default();
    assert!(!kb.has_custom_bindings());
    assert_eq!(kb.bindings().len(), ShortcutAction::ALL.len());

    // Every default shortcut should be conflict-free.
    for action in ShortcutAction::ALL {
        let combo = kb.get(action);
        assert!(
            kb.conflicts_for(action, &combo).is_empty(),
            "default conflict for {action:?} ({combo})"
        );
    }

    // Binding CommandPalette to OpenRecording's combo detects a conflict.
    let open_rec = kb.get(ShortcutAction::OpenRecording);
    assert_eq!(
        kb.conflicts_for(ShortcutAction::CommandPalette, &open_rec),
        vec![ShortcutAction::OpenRecording]
    );

    // Ctrl++ conflicts with UiZoomIn (Ctrl+=).
    let ctrl_plus = KeyCombo::parse("Ctrl++").unwrap();
    assert_eq!(
        kb.conflicts_for(ShortcutAction::CommandPalette, &ctrl_plus),
        vec![ShortcutAction::UiZoomIn]
    );

    // Reassign swaps the conflicting action cleanly.
    let old_palette = kb.get(ShortcutAction::CommandPalette);
    let affected = kb.reassign(ShortcutAction::CommandPalette, open_rec.clone());
    assert_eq!(affected, vec![ShortcutAction::OpenRecording]);
    assert_eq!(kb.get(ShortcutAction::CommandPalette), open_rec);
    assert_eq!(kb.get(ShortcutAction::OpenRecording), old_palette);
    assert_eq!(kb.customized_count(), 2);

    kb.reset(ShortcutAction::CommandPalette);
    assert!(kb.is_default(ShortcutAction::CommandPalette));
    kb.reset_all();
    assert!(!kb.has_custom_bindings());
}

#[test]
fn serialization_roundtrips_and_fills_missing_defaults() {
    let mut kb = Keybindings::default();
    kb.set(
        ShortcutAction::ToggleInspector,
        KeyCombo::parse("Ctrl+Alt+B").unwrap(),
    );
    let json = serde_json::to_string(&kb).unwrap();
    let restored: Keybindings = serde_json::from_str(&json).unwrap();
    assert_eq!(restored, kb);
    assert_eq!(
        restored.display_for(ShortcutAction::ToggleInspector),
        "Ctrl+Alt+B"
    );

    // Partial JSON (e.g. older settings.json) fills remaining defaults.
    let partial: Keybindings =
        serde_json::from_str(r#"{"open_settings":"Ctrl+;","ui_zoom_in":"Ctrl++"}"#).unwrap();
    assert_eq!(partial.display_for(ShortcutAction::OpenSettings), "Ctrl+;");
    assert_eq!(partial.display_for(ShortcutAction::UiZoomIn), "Ctrl++");
    assert_eq!(
        partial.get(ShortcutAction::BuildFirmware),
        ShortcutAction::BuildFirmware.default_combo()
    );
}
