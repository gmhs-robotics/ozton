//! Persisted desktop settings and recent projects.
use std::{collections::BTreeMap, fs, path::PathBuf};

use serde::{Deserialize, Serialize};

use crate::{app::keybindings::Keybindings, theme, write_json, App};

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct Preferences {
    pub(crate) recent: Vec<PathBuf>,
    pub(crate) light: bool,
    pub(crate) color_scheme: Option<theme::ColorScheme>,
    pub(crate) theme_id: Option<String>,
    pub(crate) theme_variants: BTreeMap<String, String>,
    pub(crate) last_project: Option<PathBuf>,
    pub(crate) reopen_last_project: Option<bool>,
    pub(crate) accent: theme::Accent,
    pub(crate) scale: Option<f32>,
    pub(crate) nav_width: Option<f32>,
    pub(crate) inspector_width: Option<f32>,
    pub(crate) robot_inspector_width: Option<f32>,
    pub(crate) terminal_height: Option<f32>,
    pub(crate) split_ratio: Option<f32>,
    pub(crate) default_orthographic: Option<bool>,
    pub(crate) show_preview_field: Option<bool>,
    pub(crate) render_high_quality: Option<bool>,
    pub(crate) render_detail: Option<bool>,
    pub(crate) render_reflections: Option<bool>,
    pub(crate) render_shadows: Option<bool>,
    pub(crate) render_full_cad: Option<bool>,
    pub(crate) show_render_stats: Option<bool>,
    pub(crate) default_slot: Option<u8>,
    pub(crate) default_logging_build: Option<bool>,
    pub(crate) default_cold_upload: Option<bool>,
    pub(crate) keybindings: Keybindings,
}

pub(crate) const UI_SCALE_MIN: f32 = 0.8;
pub(crate) const UI_SCALE_MAX: f32 = 2.0;
pub(crate) const UI_SCALE_STEP: f32 = 0.1;

pub(crate) const DEFAULT_NAV_WIDTH: f32 = 240.0;
pub(crate) const DEFAULT_INSPECTOR_WIDTH: f32 = 288.0;
pub(crate) const DEFAULT_ROBOT_INSPECTOR_WIDTH: f32 = 360.0;
pub(crate) const DEFAULT_TERMINAL_HEIGHT: f32 = 240.0;
pub(crate) const DEFAULT_SPLIT_RATIO: f32 = 0.5;

fn finite_clamp(value: Option<f32>, default: f32, min: f32, max: f32) -> f32 {
    value
        .filter(|v| v.is_finite())
        .unwrap_or(default)
        .clamp(min, max)
}

impl Preferences {
    pub(crate) fn ui_scale(&self) -> f32 {
        finite_clamp(self.scale, 1.0, UI_SCALE_MIN, UI_SCALE_MAX)
    }

    pub(crate) fn zoom_in(&mut self) -> f32 {
        let next = ((self.ui_scale() + UI_SCALE_STEP) * 10.0).round() / 10.0;
        let clamped = next.clamp(UI_SCALE_MIN, UI_SCALE_MAX);
        self.scale = if (clamped - 1.0).abs() < 0.001 {
            None
        } else {
            Some(clamped)
        };
        self.ui_scale()
    }

    pub(crate) fn zoom_out(&mut self) -> f32 {
        let next = ((self.ui_scale() - UI_SCALE_STEP) * 10.0).round() / 10.0;
        let clamped = next.clamp(UI_SCALE_MIN, UI_SCALE_MAX);
        self.scale = if (clamped - 1.0).abs() < 0.001 {
            None
        } else {
            Some(clamped)
        };
        self.ui_scale()
    }

    pub(crate) fn zoom_reset(&mut self) -> f32 {
        self.scale = None;
        self.ui_scale()
    }
    pub(crate) fn nav_width(&self) -> f32 {
        finite_clamp(self.nav_width, DEFAULT_NAV_WIDTH, 160.0, 440.0)
    }
    pub(crate) fn inspector_width(&self, robot: bool) -> f32 {
        if robot {
            finite_clamp(
                self.robot_inspector_width,
                DEFAULT_ROBOT_INSPECTOR_WIDTH,
                240.0,
                720.0,
            )
        } else {
            finite_clamp(self.inspector_width, DEFAULT_INSPECTOR_WIDTH, 220.0, 640.0)
        }
    }
    pub(crate) fn terminal_height(&self) -> f32 {
        finite_clamp(
            self.terminal_height,
            DEFAULT_TERMINAL_HEIGHT,
            120.0,
            f32::MAX,
        )
    }
    pub(crate) fn split_ratio(&self) -> f32 {
        finite_clamp(self.split_ratio, DEFAULT_SPLIT_RATIO, 0.2, 0.8)
    }
    pub(crate) fn reopen_last_project(&self) -> bool {
        self.reopen_last_project.unwrap_or(true)
    }
    pub(crate) fn default_orthographic(&self) -> bool {
        self.default_orthographic.unwrap_or(true)
    }
    pub(crate) fn show_preview_field(&self) -> bool {
        self.show_preview_field.unwrap_or(false)
    }
    pub(crate) fn render_high_quality(&self) -> bool {
        self.render_high_quality.unwrap_or(false)
    }
    pub(crate) fn render_detail(&self) -> bool {
        self.render_detail.unwrap_or(true)
    }
    pub(crate) fn render_reflections(&self) -> bool {
        self.render_reflections.unwrap_or(true)
    }
    pub(crate) fn render_shadows(&self) -> bool {
        self.render_shadows.unwrap_or(true)
    }
    pub(crate) fn render_full_cad(&self) -> bool {
        self.render_full_cad.unwrap_or(false)
    }
    pub(crate) fn show_render_stats(&self) -> bool {
        self.show_render_stats.unwrap_or(false)
    }
    pub(crate) fn default_slot(&self) -> u8 {
        self.default_slot.unwrap_or(1).clamp(1, 8)
    }
    pub(crate) fn default_logging_build(&self) -> bool {
        self.default_logging_build.unwrap_or(false)
    }
    pub(crate) fn default_cold_upload(&self) -> bool {
        self.default_cold_upload.unwrap_or(false)
    }

    pub(crate) fn reset_layout(&mut self) {
        self.nav_width = None;
        self.inspector_width = None;
        self.robot_inspector_width = None;
        self.terminal_height = None;
        self.split_ratio = None;
    }

    pub(crate) fn has_custom_layout(&self) -> bool {
        self.nav_width.is_some()
            || self.inspector_width.is_some()
            || self.robot_inspector_width.is_some()
            || self.terminal_height.is_some()
            || self.split_ratio.is_some()
    }

    pub(crate) fn has_custom_device_defaults(&self) -> bool {
        self.scheme() != theme::ColorScheme::Dark
            || self.active_theme_id() != theme::OZTON_THEME_ID
            || !self.theme_variants.is_empty()
            || self.accent != theme::Accent::default()
            || self.scale.is_some()
            || self.has_custom_layout()
            || !self.reopen_last_project()
            || !self.default_orthographic()
            || self.show_preview_field()
            || self.render_high_quality()
            || !self.render_detail()
            || !self.render_reflections()
            || !self.render_shadows()
            || self.render_full_cad()
            || self.show_render_stats()
            || self.default_slot.is_some()
            || self.default_logging_build.is_some()
            || self.default_cold_upload.is_some()
            || self.keybindings.has_custom_bindings()
    }

    /// Resets device-level preferences back to factory defaults while preserving project history.
    pub(crate) fn restore_device_defaults(&mut self) {
        let recent = std::mem::take(&mut self.recent);
        let last_project = self.last_project.take();
        *self = Self {
            recent,
            last_project,
            ..Self::default()
        };
    }

    pub(crate) fn scheme(&self) -> theme::ColorScheme {
        self.color_scheme.unwrap_or(if self.light {
            theme::ColorScheme::Light
        } else {
            theme::ColorScheme::Dark
        })
    }

    pub(crate) fn set_scheme(&mut self, scheme: theme::ColorScheme) {
        self.color_scheme = Some(scheme);
        self.light = matches!(scheme, theme::ColorScheme::Light);
    }

    pub(crate) fn active_theme_id(&self) -> &str {
        self.theme_id
            .as_deref()
            .filter(|id| !id.trim().is_empty())
            .unwrap_or(theme::OZTON_THEME_ID)
    }

    pub(crate) fn set_active_theme(&mut self, id: impl Into<String>) {
        self.theme_id = Some(id.into());
    }

    pub(crate) fn set_variant(&mut self, theme_id: &str, variant_id: impl Into<String>) {
        self.theme_variants
            .insert(theme_id.to_owned(), variant_id.into());
    }

    pub(crate) fn resolve_palette(
        &self,
        catalog: &mut theme::ThemeCatalog,
        system_light: bool,
    ) -> theme::Palette {
        let prefer_light = self.scheme().prefers_light(system_light);
        let (is_light, colors) = catalog.resolve(
            self.active_theme_id(),
            prefer_light,
            self.accent,
            &self.theme_variants,
        );
        colors.to_palette(is_light)
    }

    pub(crate) fn resolved_is_light(
        &self,
        catalog: &mut theme::ThemeCatalog,
        system_light: bool,
    ) -> bool {
        let prefer_light = self.scheme().prefers_light(system_light);
        catalog
            .resolve(
                self.active_theme_id(),
                prefer_light,
                self.accent,
                &self.theme_variants,
            )
            .0
    }
}

pub(crate) fn prefs_path() -> PathBuf {
    ozton_analysis::journal::settings_dir().join("settings.json")
}

impl Preferences {
    pub(crate) fn load() -> Self {
        fs::File::open(prefs_path())
            .ok()
            .and_then(|file| serde_json::from_reader(file).ok())
            .unwrap_or_default()
    }

    pub(crate) fn remember(&mut self, path: &std::path::Path) {
        self.recent.retain(|recent| recent != path);
        self.recent.insert(0, path.to_owned());
        self.last_project = Some(path.to_owned());
    }
}

impl App {
    pub(crate) fn persist_preferences(&mut self) {
        let path = prefs_path();
        if let Some(parent) = path.parent() {
            if let Err(error) = fs::create_dir_all(parent) {
                self.fail(error);
                return;
            }
        }
        if let Err(error) = write_json(&path, &self.prefs) {
            self.fail(error);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recent_projects_are_unique_and_most_recent_first() {
        let mut prefs = Preferences::default();
        for i in 0..15 {
            prefs.remember(&PathBuf::from(i.to_string()));
        }
        prefs.remember(std::path::Path::new("5"));
        assert_eq!(prefs.recent.len(), 15);
        assert_eq!(prefs.recent.last(), Some(&PathBuf::from("0")));
        assert_eq!(prefs.last_project.as_ref(), prefs.recent.first());
        assert_eq!(prefs.recent[1], PathBuf::from("14"));
        assert_eq!(
            prefs.recent.iter().filter(|p| p.as_os_str() == "5").count(),
            1
        );
    }

    #[test]
    fn legacy_light_bool_migrates_and_system_resolves_via_catalog() {
        let mut catalog = theme::ThemeCatalog::default();
        let legacy: Preferences = serde_json::from_str(r#"{"light":true}"#).unwrap();
        assert_eq!(legacy.scheme(), theme::ColorScheme::Light);
        assert!(legacy.resolved_is_light(&mut catalog, false));

        let mut prefs = Preferences::default();
        prefs.set_scheme(theme::ColorScheme::System);
        assert!(prefs.resolved_is_light(&mut catalog, true));
        assert!(!prefs.resolved_is_light(&mut catalog, false));

        // Missing theme id falls back to Ozton loaded on demand.
        prefs.set_active_theme("nonexistent-theme");
        let palette = prefs.resolve_palette(&mut catalog, false);
        assert!(!palette.is_light);
    }

    #[test]
    fn restore_device_defaults_keeps_project_history_and_resets_overrides() {
        let mut prefs = Preferences::default();
        prefs.remember(std::path::Path::new("/tmp/robot/Cargo.toml"));
        assert!(!prefs.has_custom_device_defaults());

        prefs.set_scheme(theme::ColorScheme::Light);
        prefs.scale = Some(1.2);
        prefs.nav_width = Some(300.0);
        prefs.reopen_last_project = Some(false);
        prefs.default_slot = Some(4);
        assert!(prefs.has_custom_device_defaults());

        prefs.restore_device_defaults();
        assert!(!prefs.has_custom_device_defaults());
        assert_eq!(prefs.recent.len(), 1);
        assert!(prefs.last_project.is_some());
        assert_eq!(prefs.ui_scale(), 1.0);
        assert!(prefs.reopen_last_project());
        assert_eq!(prefs.default_slot(), 1);
    }

    #[test]
    fn ui_zoom_steps_clamp_to_bounds_and_reset_to_default() {
        let mut prefs = Preferences::default();
        assert_eq!(prefs.ui_scale(), 1.0);
        assert_eq!(prefs.scale, None);

        assert!((prefs.zoom_in() - 1.1).abs() < 1e-5);
        assert_eq!(prefs.scale, Some(1.1));
        assert!((prefs.zoom_out() - 1.0).abs() < 1e-5);
        assert_eq!(prefs.scale, None);

        for _ in 0..20 {
            prefs.zoom_in();
        }
        assert!((prefs.ui_scale() - UI_SCALE_MAX).abs() < 1e-5);
        assert_eq!(prefs.scale, Some(UI_SCALE_MAX));

        assert!((prefs.zoom_reset() - 1.0).abs() < 1e-5);
        assert_eq!(prefs.scale, None);

        for _ in 0..20 {
            prefs.zoom_out();
        }
        assert!((prefs.ui_scale() - UI_SCALE_MIN).abs() < 1e-5);
        assert_eq!(prefs.scale, Some(UI_SCALE_MIN));
    }

    #[test]
    fn preferences_roundtrip_embeds_keybindings_in_settings_json() {
        use crate::app::keybindings::{KeyCombo, ShortcutAction};

        let mut prefs = Preferences::default();
        prefs.keybindings.set(
            ShortcutAction::OpenSettings,
            KeyCombo::parse("Ctrl+Shift+,").unwrap(),
        );
        assert!(prefs.has_custom_device_defaults());

        let json = serde_json::to_string(&prefs).unwrap();
        let loaded: Preferences = serde_json::from_str(&json).unwrap();
        assert_eq!(
            loaded.keybindings.display_for(ShortcutAction::OpenSettings),
            "Ctrl+Shift+,"
        );
        assert_eq!(
            loaded.keybindings.get(ShortcutAction::UiZoomIn),
            ShortcutAction::UiZoomIn.default_combo()
        );
    }
}
