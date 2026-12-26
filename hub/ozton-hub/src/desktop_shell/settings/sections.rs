//! General, Workspace, Viewport & 3D, and Keybindings settings panels.
use gpui::{prelude::*, *};

use super::primitives::{
    kbd_cap, outline_btn, section_block, segmented_choices, setting_row, stepper_control,
    toggle_switch,
};
use crate::{
    desktop_preferences::{
        DEFAULT_INSPECTOR_WIDTH, DEFAULT_NAV_WIDTH, DEFAULT_ROBOT_INSPECTOR_WIDTH,
        DEFAULT_SPLIT_RATIO, DEFAULT_TERMINAL_HEIGHT,
    },
    desktop_shell::Hub,
    theme::{ColorScheme, Palette},
};

impl Hub {
    pub(super) fn render_general_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let prefs = &self.model.prefs;
        let reopen = prefs.reopen_last_project();
        let recent_count = prefs.recent.len();
        let ui_scale = prefs.ui_scale();
        let scheme = prefs.scheme();
        let inspector_visible = self.panels.inspector_visible;
        let terminal_visible = self.model.terminal.open;

        let startup_section = section_block(
            "Startup & Projects",
            None,
            vec![
                setting_row(
                    "Reopen last project on launch",
                    "Automatically load your most recent robot project when Ozton Hub starts.",
                    hi == Some("reopen-last-project"),
                    toggle_switch("set-reopen", reopen, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.reopen_last_project();
                        hub.model.prefs.reopen_last_project = Some(next);
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Recent projects",
                    if recent_count == 0 {
                        "No recent project folders saved on this device.".to_owned()
                    } else {
                        format!(
                            "{recent_count} project{} remembered in the launcher.",
                            if recent_count == 1 { "" } else { "s" }
                        )
                    },
                    hi == Some("recent-projects"),
                    outline_btn(
                        "set-clear-recent",
                        Some("trash"),
                        "Clear recent",
                        recent_count > 0,
                        p,
                        cx,
                        |hub, _, _| {
                            hub.model.prefs.recent.clear();
                            hub.model.persist_preferences();
                            hub.model.succeed("Cleared recent projects");
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let interface_section = section_block(
            "Interface",
            None,
            vec![
                setting_row(
                    "Color scheme",
                    "Follow your operating system appearance or lock light or dark mode. Open Appearance for themes and accents.",
                    hi == Some("quick-color-scheme"),
                    segmented_choices(
                        "gen-scheme",
                        &ColorScheme::ALL,
                        scheme,
                        p,
                        cx,
                        |hub, next| {
                            hub.model.prefs.set_scheme(next);
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Interface scale",
                    "Scale desktop typography and spacing between 80% and 200%.",
                    hi == Some("ui-scale"),
                    stepper_control(
                        "gen-scale",
                        format!("{:.0}%", ui_scale * 100.0),
                        ui_scale > 0.81,
                        ui_scale < 1.99,
                        prefs.scale.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = (hub.model.prefs.ui_scale() - 0.1).clamp(0.8, 2.0);
                            hub.model.prefs.scale = Some((next * 10.0).round() / 10.0);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.ui_scale() + 0.1).clamp(0.8, 2.0);
                            hub.model.prefs.scale = Some((next * 10.0).round() / 10.0);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.scale = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let panels_section = section_block(
            "Panels",
            None,
            vec![
                setting_row(
                    "Inspector sidebar",
                    "Show the right-hand inspector beside Robot and Field viewports.",
                    hi == Some("toggle-inspector"),
                    toggle_switch(
                        "set-inspector-vis",
                        inspector_visible,
                        true,
                        p,
                        cx,
                        |hub, _, _| {
                            hub.toggle_inspector();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Terminal panel",
                    "Show the docked output console and shell drawer along the bottom.",
                    hi == Some("toggle-terminal"),
                    toggle_switch(
                        "set-terminal-vis",
                        terminal_visible,
                        true,
                        p,
                        cx,
                        |hub, _, _| {
                            hub.model.terminal.toggle();
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(startup_section)
            .child(interface_section)
            .child(panels_section)
    }

    pub(super) fn render_workspace_settings(
        &self,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Div {
        let hi = self.settings.highlighted_id;
        let prefs = &self.model.prefs;
        let nav_w = prefs.nav_width();
        let insp_w = prefs.inspector_width(false);
        let robot_w = prefs.inspector_width(true);
        let term_limit = crate::desktop_shell::resize::TerminalSize::resolve(
            &self.model,
            f32::from(w.viewport_size().height),
        )
        .limit;
        let term_h = prefs.terminal_height().min(term_limit);
        let split = prefs.split_ratio();
        let has_custom = prefs.has_custom_layout();

        let dimensions = section_block(
            "Panel dimensions",
            Some("Saved on this device. Drag any pane divider or double-click a divider to reset it directly."),
            vec![
                setting_row(
                    "Navigator sidebar width",
                    format!("Width of the left workspace and sources sidebar (default {DEFAULT_NAV_WIDTH:.0} px)."),
                    hi == Some("nav-width"),
                    stepper_control(
                        "ws-nav-w",
                        format!("{nav_w:.0} px"),
                        nav_w > 160.0,
                        nav_w < 440.0,
                        prefs.nav_width.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = (hub.model.prefs.nav_width() - 16.0).clamp(160.0, 440.0);
                            hub.model.prefs.nav_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.nav_width() + 16.0).clamp(160.0, 440.0);
                            hub.model.prefs.nav_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.nav_width = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Field inspector width",
                    format!("Width of the Field session inspector panel (default {DEFAULT_INSPECTOR_WIDTH:.0} px)."),
                    hi == Some("inspector-width"),
                    stepper_control(
                        "ws-insp-w",
                        format!("{insp_w:.0} px"),
                        insp_w > 220.0,
                        insp_w < 640.0,
                        prefs.inspector_width.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = (hub.model.prefs.inspector_width(false) - 16.0).clamp(220.0, 640.0);
                            hub.model.prefs.inspector_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.inspector_width(false) + 16.0).clamp(220.0, 640.0);
                            hub.model.prefs.inspector_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.inspector_width = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Robot inspector width",
                    format!("Width of the Robot setup inspector panel (default {DEFAULT_ROBOT_INSPECTOR_WIDTH:.0} px)."),
                    hi == Some("robot-inspector-width"),
                    stepper_control(
                        "ws-robot-w",
                        format!("{robot_w:.0} px"),
                        robot_w > 240.0,
                        robot_w < 720.0,
                        prefs.robot_inspector_width.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = (hub.model.prefs.inspector_width(true) - 16.0).clamp(240.0, 720.0);
                            hub.model.prefs.robot_inspector_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.inspector_width(true) + 16.0).clamp(240.0, 720.0);
                            hub.model.prefs.robot_inspector_width = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.robot_inspector_width = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Terminal panel height",
                    format!("Height of the docked terminal drawer (default {DEFAULT_TERMINAL_HEIGHT:.0} px)."),
                    hi == Some("terminal-height"),
                    stepper_control(
                        "ws-term-h",
                        format!("{term_h:.0} px"),
                        term_h > 120.0,
                        term_h < term_limit,
                        prefs.terminal_height.is_some(),
                        p,
                        cx,
                        move |hub| {
                            let next = (term_h - 24.0).max(120.);
                            hub.model.prefs.terminal_height = Some(next);
                            hub.model.persist_preferences();
                        },
                        move |hub| {
                            let next = (term_h + 24.0).min(term_limit);
                            hub.model.prefs.terminal_height = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.terminal_height = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Split viewport ratio",
                    format!("Primary pane share when Field sessions are split side by side (default {:.0}%).", DEFAULT_SPLIT_RATIO * 100.0),
                    hi == Some("split-ratio"),
                    stepper_control(
                        "ws-split",
                        format!("{:.0}%", split * 100.0),
                        split > 0.21,
                        split < 0.79,
                        prefs.split_ratio.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = (hub.model.prefs.split_ratio() - 0.05).clamp(0.2, 0.8);
                            hub.model.prefs.split_ratio = Some((next * 20.0).round() / 20.0);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.split_ratio() + 0.05).clamp(0.2, 0.8);
                            hub.model.prefs.split_ratio = Some((next * 20.0).round() / 20.0);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.split_ratio = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let reset = section_block(
            "Layout",
            None,
            vec![setting_row(
                "Reset panel sizes",
                "Restore navigator, inspectors, terminal height, and split ratio to their default measurements.",
                hi == Some("reset-layout"),
                outline_btn(
                    "ws-reset-all",
                    Some("rotate_ccw"),
                    "Reset layout",
                    has_custom,
                    p,
                    cx,
                    |hub, _, _| {
                        hub.model.prefs.reset_layout();
                        hub.model.persist_preferences();
                        hub.model.succeed("Workspace panel sizes reset");
                    },
                ),
                p,
            )
            .into_any_element()],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(dimensions)
            .child(reset)
    }

    pub(super) fn render_viewport_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let prefs = &self.model.prefs;
        let ortho = prefs.default_orthographic();
        let preview_field = prefs.show_preview_field();
        let high_quality = prefs.render_high_quality();
        let detail = prefs.render_detail();
        let reflections = prefs.render_reflections();
        let shadows = prefs.render_shadows();
        let full_cad = prefs.render_full_cad();
        let stats = prefs.show_render_stats();

        let camera_section = section_block(
            "Camera & Scene",
            Some("Changes apply immediately to open viewports and are saved as defaults for new sessions."),
            vec![
                setting_row(
                    "Default camera projection",
                    "Orthographic preserves parallel measurements; perspective adds natural depth foreshortening.",
                    hi == Some("viewport-projection"),
                    segmented_choices(
                        "vp-proj",
                        &[(true, "Orthographic"), (false, "Perspective")],
                        ortho,
                        p,
                        cx,
                        |hub, next| {
                            hub.model.prefs.default_orthographic = Some(next);
                            hub.model.apply_viewport_prefs();
                            hub.mark_all_viewports_dirty();
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Show field in Robot preview",
                    "Render the full field perimeter behind the robot on the Robot setup workspace.",
                    hi == Some("viewport-preview-field"),
                    toggle_switch("vp-preview-field", preview_field, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.show_preview_field();
                        hub.model.prefs.show_preview_field = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let rendering_section = section_block(
            "Rendering",
            None,
            vec![
                setting_row(
                    "High quality lighting",
                    "Use softer shadows and material-specific highlights. Requires more GPU time.",
                    hi == Some("viewport-quality"),
                    toggle_switch("vp-quality", high_quality, true, p, cx, |hub, _, _| {
                        hub.model.prefs.render_high_quality = Some(!hub.model.prefs.render_high_quality());
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Surface detail",
                    "Enable procedural foam tile, polycarbonate, and brushed metal textures in 3D viewports.",
                    hi == Some("viewport-detail"),
                    toggle_switch("vp-detail", detail, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.render_detail();
                        hub.model.prefs.render_detail = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Reflections",
                    "Render specular environment reflections on metallic and glossy CAD surfaces.",
                    hi == Some("viewport-reflections"),
                    toggle_switch("vp-reflections", reflections, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.render_reflections();
                        hub.model.prefs.render_reflections = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Shadows",
                    "Cast soft directional shadows from opaque robot and field geometry.",
                    hi == Some("viewport-shadows"),
                    toggle_switch("vp-shadows", shadows, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.render_shadows();
                        hub.model.prefs.render_shadows = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Full CAD geometry",
                    "Bypass level-of-detail simplification to draw full imported robot meshes.",
                    hi == Some("viewport-full-cad"),
                    toggle_switch("vp-full-cad", full_cad, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.render_full_cad();
                        hub.model.prefs.render_full_cad = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Render statistics",
                    "Overlay frame timing and draw statistics on active 3D viewports.",
                    hi == Some("viewport-stats"),
                    toggle_switch("vp-stats", stats, true, p, cx, |hub, _, _| {
                        let next = !hub.model.prefs.show_render_stats();
                        hub.model.prefs.show_render_stats = Some(next);
                        hub.model.apply_viewport_prefs();
                        hub.mark_all_viewports_dirty();
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(camera_section)
            .child(rendering_section)
    }

    pub(super) fn render_keybindings_settings(&self, p: Palette) -> Div {
        let hi = self.settings.highlighted_id == Some("keybindings-list");
        let shortcut_row = |title: &'static str, desc: &'static str, keys: &[&'static str]| {
            let caps = div()
                .flex()
                .items_center()
                .gap_1()
                .children(keys.iter().map(|&k| kbd_cap(k, p)));
            setting_row(title, desc, hi, caps, p).into_any_element()
        };

        let general = section_block(
            "Workspace",
            None,
            vec![
                shortcut_row(
                    "Open Settings",
                    "Open or close the Settings window.",
                    &["Ctrl", ","],
                ),
                shortcut_row(
                    "Quick Actions",
                    "Search workspace pages and commands.",
                    &["F1"],
                ),
                shortcut_row(
                    "Command Palette",
                    "Alternate shortcut for Quick Actions.",
                    &["Ctrl", "K"],
                ),
                shortcut_row(
                    "Open recording",
                    "Browse and open a binary telemetry log.",
                    &["Ctrl", "O"],
                ),
                shortcut_row(
                    "Save changes",
                    "Save robot settings and behavior profiles.",
                    &["Ctrl", "S"],
                ),
                shortcut_row(
                    "Close tab or project",
                    "Close the active field tab or the current project.",
                    &["Ctrl", "W"],
                ),
                shortcut_row(
                    "Quit",
                    "Finish recordings and close Ozton Hub.",
                    &["Ctrl", "Q"],
                ),
                shortcut_row("Undo", "Undo a behavior edit.", &["Ctrl", "Z"]),
                shortcut_row(
                    "Redo",
                    "Restore an undone behavior edit.",
                    &["Ctrl", "Shift", "Z"],
                ),
                shortcut_row(
                    "Toggle terminal",
                    "Show or hide the bottom output console.",
                    &["Ctrl", "`"],
                ),
                shortcut_row(
                    "Dismiss overlay",
                    "Close the active dialog, menu, or settings.",
                    &["Esc"],
                ),
            ],
            p,
        );

        let deploy = section_block(
            "Firmware & Deploy",
            None,
            vec![
                shortcut_row(
                    "Build firmware",
                    "Compile and stage a release artifact.",
                    &["Ctrl", "Shift", "B"],
                ),
                shortcut_row(
                    "Build & upload",
                    "Transfer firmware to the active Brain slot.",
                    &["Ctrl", "Shift", "U"],
                ),
                shortcut_row(
                    "Build, upload & run",
                    "Deploy and immediately start on the Brain.",
                    &["Ctrl", "Shift", "R"],
                ),
                shortcut_row(
                    "Run recording",
                    "Open the latest recording session.",
                    &["F5"],
                ),
            ],
            p,
        );

        let viewport = section_block(
            "Viewport & Replay",
            None,
            vec![
                shortcut_row(
                    "Play / Pause replay",
                    "Toggle playback for recordings, stopped sims, and logs.",
                    &["Space", "K"],
                ),
                shortcut_row(
                    "Seek backward / forward",
                    "Jump 5 seconds (hold Shift for 1 second).",
                    &["J", "L"],
                ),
                shortcut_row(
                    "Step one sample",
                    "Pause and move to the previous or next logged timestamp.",
                    &[",", "."],
                ),
                shortcut_row(
                    "Playback speed",
                    "Step playback rate between 0.25× and 4×.",
                    &["[", "]"],
                ),
                shortcut_row(
                    "Jump to start",
                    "Move the replay cursor to 00:00.00.",
                    &["0"],
                ),
                shortcut_row(
                    "Jump to end / live",
                    "Skip to the end, or resume live tail when streaming.",
                    &["End"],
                ),
                shortcut_row(
                    "Fit field in view",
                    "Reframe the camera around the entire field.",
                    &["F"],
                ),
                shortcut_row(
                    "Reset camera",
                    "Restore default orthographic azimuth and pitch.",
                    &["Home"],
                ),
                shortcut_row(
                    "Orbit camera",
                    "Rotate camera in 15° steps (Ctrl: 5°, Shift: 90°).",
                    &["Arrows"],
                ),
                shortcut_row(
                    "Pan camera",
                    "Slide the viewport focus laterally.",
                    &["Ctrl", "Shift", "Arrows"],
                ),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(general)
            .child(deploy)
            .child(viewport)
    }

    pub(super) fn mark_all_viewports_dirty(&mut self) {
        for view in self.views.values_mut() {
            view.dirty = true;
        }
    }
}
