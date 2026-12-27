//! One headless suite for the desktop application. Run with cargo test -p ozton-hub --lib.
use std::{
    fs,
    sync::{Arc, Mutex},
    time::Duration,
};

use strum::IntoEnumIterator;

use crate::{
    app::{
        keybindings::{KeyCombo, ShortcutAction},
        preferences::Preferences,
    },
    build_progress::{BuildProgress, Phase},
    replay::{
        capture::{Recording, View},
        Replay,
    },
    theme::{self, ThemeColors, ThemeDef},
    App,
};

#[test]
fn project_requires_its_own_cad() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let name = "blank";
    fs::write(root.join("Cargo.toml"), "[package]\nname = \"blank\"\n").unwrap();

    let mut app = App::default();
    app.open_project(root.to_owned());
    assert!(app.project.is_none());
    assert!(app
        .feedback
        .last_error()
        .unwrap()
        .contains("Project CAD is required"));

    crate::project::init(root, name.into()).unwrap();
    let sim_config = app.sim_config.for_project(root).unwrap();
    assert!(sim_config.bundle().is_none());

    // An incomplete real bundle must surface its error even beside the template scene.
    fs::create_dir(root.join(ozton_sim_core::BUNDLE_DIR)).unwrap();
    assert!(sim_config.for_project(root).is_err());
}

#[test]
fn project_firmware_choices_survive_save_and_override_app_defaults() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    fs::write(
        root.join("Cargo.toml"),
        "[package]\nname = \"robot\"\n[features]\nlogging = []\ntelemetry = []\n",
    )
    .unwrap();
    let mut project = crate::project::Project::new("Robot".into());
    project.firmware = crate::project::FirmwareSettings {
        slot: Some(7),
        logging: Some(false),
        cold_upload: Some(true),
        features: vec!["telemetry".into()],
    };
    let mut app = App {
        manifest: Some(root.join("ozton.json")),
        project: Some(project),
        dirty: true,
        ..App::default()
    };
    assert!(app.save_changes());

    let restored = crate::project::load(root).unwrap();
    assert_eq!(restored.firmware, app.project.unwrap().firmware);
    let defaults = Preferences {
        default_slot: Some(2),
        default_logging_build: Some(true),
        default_cold_upload: Some(false),
        ..Preferences::default()
    };
    app.deployment.set_root(Some(root));
    app.deployment
        .apply_project_settings(&restored.firmware, &defaults);
    assert_eq!(app.deployment.target_slot(), 7);
    assert!(!app.deployment.logging);
    assert!(app.deployment.cold);

    let old_project = crate::project::Project::new("Older project".into());
    app.deployment
        .apply_project_settings(&old_project.firmware, &defaults);
    assert_eq!(app.deployment.target_slot(), 2);
    assert!(app.deployment.logging);
    assert!(!app.deployment.cold);
}

#[test]
fn project_with_a_cad_bundle_waits_for_the_robot_mesh() {
    let root =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut app = App::default();
    app.open_project(root);
    assert!(app.loading_project(), "{:?}", app.feedback.last_error());
    assert!(app.project.is_none());
    assert!(app.manifest.is_none());
}

#[test]
fn project_history_and_shortcuts_survive_a_settings_upgrade() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("settings.json");
    let mut prefs: Preferences =
        serde_json::from_str(r#"{"light":true,"keybindings":{"open_settings":"Ctrl+;"}}"#).unwrap();
    let a = dir.path().join("a");
    let b = dir.path().join("b");
    for project in [&a, &b, &a] {
        prefs.remember(project);
    }
    let keys = &mut prefs.keybindings;
    assert_eq!(keys.display_for(ShortcutAction::OpenSettings), "Ctrl+;");
    for action in ShortcutAction::iter() {
        let combo = keys.get(action);
        assert_eq!(combo.to_string().parse::<KeyCombo>().unwrap(), *combo);
        assert!(keys.conflict_for(action, combo).is_none(), "{action:?}");
    }
    let other = keys.get(ShortcutAction::QuickActions).clone();
    assert_eq!(
        keys.conflict_for(ShortcutAction::OpenSettings, &other),
        Some(ShortcutAction::QuickActions)
    );
    keys.reassign(ShortcutAction::OpenSettings, other.clone());
    crate::write_json(&path, &prefs).unwrap();
    let mut loaded: Preferences = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
    assert_eq!(loaded.keybindings.get(ShortcutAction::OpenSettings), &other);
    assert_eq!(
        loaded.keybindings.display_for(ShortcutAction::QuickActions),
        "Ctrl+;"
    );
    loaded.keybindings.reset(ShortcutAction::QuickActions);
    assert_eq!(
        loaded.keybindings.display_for(ShortcutAction::OpenSettings),
        "Ctrl+;"
    );
    assert!(loaded.keybindings.is_default(ShortcutAction::QuickActions));
    loaded.restore_device_defaults();
    assert_eq!(loaded.recent, [a, b]);
    assert!(!loaded.keybindings.has_custom_bindings());
    assert!("Ctrl+Shift".parse::<KeyCombo>().is_err());
}

#[test]
fn obsolete_or_invalid_shortcuts_leave_other_preferences_intact() {
    let loaded: Preferences = serde_json::from_str(
        r#"{
        "recent": ["robot"],
        "theme_id": "catppuccin",
        "keybindings": {
            "retired_action": "Ctrl+R",
            "open_settings": "Ctrl+;",
            "quick_actions": "Ctrl+Shift",
            "toggle_terminal": null
        }
    }"#,
    )
    .unwrap();
    assert_eq!(loaded.recent, [std::path::PathBuf::from("robot")]);
    assert_eq!(loaded.active_theme_id(), "catppuccin");
    assert_eq!(
        loaded.keybindings.display_for(ShortcutAction::OpenSettings),
        "Ctrl+;"
    );
    assert_eq!(loaded.keybindings.customized_count(), 1);

    // Older resets could restore a default without releasing its previous owner.
    let stale: Preferences =
        serde_json::from_str(r#"{"keybindings":{"open_settings":"F1","quick_actions":"F1"}}"#)
            .unwrap();
    let keys = &stale.keybindings;
    assert_eq!(keys.display_for(ShortcutAction::OpenSettings), "F1");
    assert_eq!(keys.display_for(ShortcutAction::QuickActions), "Ctrl+,");
    let restored: Preferences =
        serde_json::from_value(serde_json::to_value(&stale).unwrap()).unwrap();
    assert_eq!(restored.keybindings, stale.keybindings);
}

#[gpui::test]
fn installed_themes_drive_native_controls_and_copy_actions(cx: &mut gpui::App) {
    use gpui_component::Theme;
    gpui_component::theme::init(cx);
    let light = ThemeColors::fallback(true);
    let dark = ThemeColors::fallback(false);
    let load = |source: &str| ThemeDef::from_toml(source, None, light, dark).unwrap();
    let directory = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("themes");
    for file in fs::read_dir(directory).unwrap() {
        let path = file.unwrap().path();
        if !path.extension().is_some_and(|ext| ext == "toml") {
            continue;
        }
        let def = load(&fs::read_to_string(&path).unwrap());
        crate::clipboard::set_text(cx, &def.to_toml().unwrap());
        let copied = cx.read_from_clipboard().unwrap().text().unwrap();
        assert_eq!(def, load(&copied));
        for is_light in [true, false] {
            let (mode, colors) = def.resolve(is_light, Default::default(), &Default::default());
            let palette = colors.to_palette(mode);
            theme::sync_gpui_theme(palette, None, cx);
            let native = Theme::global(cx);
            assert_ne!(native.is_dark(), mode);
            assert_eq!(native.colors.background, gpui::Hsla::from(palette.bg));
            assert_eq!(
                native.colors.button_primary,
                gpui::Hsla::from(palette.accent)
            );
        }
    }
    let custom = load("id='custom'\nname='Custom'\n[dark]\naccent='#123'");
    let mut expected = dark;
    expected.set(theme::colors::ColorKey::Accent, 0x112233);
    assert_eq!(custom.dark, Some(expected));
    assert!(
        ThemeDef::from_toml("name='Broken'\n[dark]\naccent='nope'", None, light, dark).is_err()
    );
}

#[test]
fn deployment_requires_a_verified_brain_even_when_the_build_is_staged() {
    let mut app = App::default();
    assert!(app.root().is_none());
    assert!(!app.busy());
    let mut progress = BuildProgress::default();
    for line in [
        "Cargo build finished",
        "Staged binary SHA-256",
        "Cargo artifact: late",
    ] {
        progress.observe(line);
    }
    assert!(progress.phase == Phase::Staged);
    assert!(app.v5.deployment_port().is_err());
    app.terminal.reveal_build();
    assert!(app.terminal.open);
    app.terminal.toggle();
    assert!(!app.terminal.open);
}

#[test]
fn companion_limits_listening_and_releases_its_socket() {
    use crate::companion::Listener;
    assert!(Listener::start_live("0.0.0.0:0".parse().unwrap()).is_err());
    let listener = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    let address = listener.address;
    assert_ne!(address.port(), 0);
    assert!(listener.cameras().is_empty());
    assert!(listener.start_camera("missing").is_err());
    drop(listener);
    std::net::TcpListener::bind(address).unwrap();
}

#[test]
fn viewport_shaders_validate_without_a_gpu() {
    for shader in [
        concat!(
            include_str!("../src/render3d/surface.wgsl"),
            include_str!("../src/render3d/lighting.wgsl")
        ),
        include_str!("../src/render3d/line.wgsl"),
        include_str!("../src/render3d/grid.wgsl"),
        include_str!("../src/render3d/shadow.wgsl"),
        include_str!("../src/render3d/textured.wgsl"),
    ] {
        let module = naga::front::wgsl::parse_str(shader).unwrap();
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap();
    }
}

#[path = "workflows.rs"]
mod workflows;
