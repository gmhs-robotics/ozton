//! General, Workspace, and Viewport & 3D settings panels.
use gpui::{prelude::*, *};

use super::{
    primitives::{
        outline_btn, path_row, section_block, segmented_choices, setting_row, stepper_control,
        toggle_switch,
    },
    PreferenceCommand as Pref,
};
use crate::{
    app::preferences::{
        DEFAULT_INSPECTOR_WIDTH, DEFAULT_NAV_WIDTH, DEFAULT_ROBOT_INSPECTOR_WIDTH,
        DEFAULT_SPLIT_RATIO, DEFAULT_TERMINAL_HEIGHT,
    },
    prefs_path,
    shell::{commands::Command, Hub},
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
                    toggle_switch("set-reopen", reopen, true, cx, |hub, w, cx| {
                        hub.dispatch(Command::Preference(Pref::ReopenProject), w, cx);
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
                        |hub, w, cx| {
                            hub.dispatch(Command::Preference(Pref::ClearRecentProjects), w, cx);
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
                            hub.model.prefs.zoom_out();
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.zoom_in();
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.zoom_reset();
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
                        cx,
                        |hub, window, cx| {
                            hub.dispatch(Command::ToggleInspector, window, cx);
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
                        cx,
                        |hub, window, cx| {
                            hub.dispatch(Command::ToggleTerminal, window, cx);
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let prefs_file = prefs_path();
        let prefs_dir = prefs_file
            .parent()
            .unwrap_or(prefs_file.as_path())
            .to_path_buf();
        let config_section = section_block(
            "Configuration",
            Some("All desktop preferences and keybindings are stored in one settings file."),
            vec![path_row(
                "path-prefs",
                "Preferences file",
                prefs_file,
                prefs_dir,
                hi == Some("storage-prefs"),
                p,
                cx,
            )],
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
            .child(config_section)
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
        let term_limit = crate::shell::resize::TerminalSize::resolve(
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
                    |hub, w, cx| {
                        hub.dispatch(Command::Preference(Pref::ResetPanelSizes), w, cx);
                    },
                ),
                p,
            )
            .into_any_element()],
            p,
        );

        let project_row = if let Some(root) = self.model.root().map(std::path::Path::to_path_buf) {
            path_row(
                "path-project",
                "Active project folder",
                root.clone(),
                root,
                hi == Some("storage-project"),
                p,
                cx,
            )
        } else {
            setting_row(
                "Active project folder",
                "Open a robot project to inspect its folder location.",
                hi == Some("storage-project"),
                div()
                    .text_size(crate::theme::ui_px(12.))
                    .text_color(p.dim)
                    .child("No project open"),
                p,
            )
            .into_any_element()
        };

        let project_folder = section_block("Project folder", None, vec![project_row], p);

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(dimensions)
            .child(reset)
            .child(project_folder)
    }

    pub(super) fn render_viewport_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let prefs = &self.model.prefs;
        let ortho = prefs.default_orthographic();
        let preview_field = prefs.show_preview_field();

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
                            hub.dispatch_preference(Pref::Projection(next));
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Show field in Robot preview",
                    "Render the full field perimeter behind the robot on the Robot setup workspace.",
                    hi == Some("viewport-preview-field"),
                    toggle_switch("vp-preview-field", preview_field, true, cx, |hub, w, cx| {
                        hub.dispatch(Command::Preference(Pref::PreviewField), w, cx);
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
            .child(self.mouse_settings(p, cx))
            .child(camera_section)
    }

    pub(super) fn mark_all_viewports_dirty(&mut self) {
        for view in self.views.values_mut() {
            view.dirty = true;
        }
    }
}
