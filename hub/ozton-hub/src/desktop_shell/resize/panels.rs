use crate::{desktop_preferences::Preferences, theme::responsive_layout};

/// Effective sizes in UI units. Only an explicit drag changes saved widths.
#[derive(Default)]
pub(in crate::desktop_shell) struct Panels {
    pub nav: f32,
    pub inspector: f32,
    pub inspector_visible: bool,
    pub(super) nav_limit: f32,
    pub(super) inspector_limit: f32,
}

impl Panels {
    pub(in crate::desktop_shell) fn resolve(
        width: f32,
        prefs: &Preferences,
        robot: bool,
        scene: bool,
        open: Option<bool>,
    ) -> Self {
        let layout = responsive_layout(width);
        let inspector_visible = open.unwrap_or(layout.show_inspector);
        let docked = scene && inspector_visible && !layout.inspector_overlay;
        // Leave enough room for playback controls and the camera toolbar.
        let budget = width - 480.;
        let minimum = if robot { 240. } else { 220. };
        let nav_limit = (budget - if docked { minimum } else { 0. }).clamp(160., 440.);
        let nav = if layout.workspace_tabs {
            prefs.nav_width().min(nav_limit)
        } else {
            0.
        };
        let inspector_limit = if layout.inspector_overlay {
            (width - 48.).max(0.)
        } else {
            (budget - nav).min(if robot { 720. } else { 640. })
        };
        Self {
            nav,
            inspector_visible,
            nav_limit,
            inspector_limit,
            inspector: prefs.inspector_width(robot).min(inspector_limit),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resize_respects_explicit_visibility_and_preserves_large_preferences() {
        let prefs = Preferences {
            nav_width: Some(440.),
            robot_inspector_width: Some(720.),
            ..Preferences::default()
        };
        let resolve = |width, open| Panels::resolve(width, &prefs, true, true, open);
        assert!(!resolve(768., None).inspector_visible);
        assert!(resolve(768., Some(true)).inspector_visible);
        assert!(!resolve(1010., Some(false)).inspector_visible);
        for width in [769., 1009., 1010., 1280., 1920.] {
            let p = resolve(width, None);
            assert!(p.inspector_visible);
            assert!(p.inspector >= 240.);
            assert!(width - p.nav - p.inspector >= 480.);
        }
        let wide = resolve(1920., None);
        assert_eq!((wide.nav, wide.inspector), (440., 720.));
    }
}
