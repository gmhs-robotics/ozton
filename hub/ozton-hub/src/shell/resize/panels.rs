use crate::{app::preferences::Preferences, theme::responsive_layout};

/// Effective sizes in UI units. Only an explicit drag changes saved widths.
#[derive(Default)]
pub(crate) struct Panels {
    pub nav: f32,
    pub inspector: f32,
    pub inspector_visible: bool,
    pub(super) nav_limit: f32,
    pub(super) inspector_limit: f32,
}

impl Panels {
    pub(crate) fn resolve(
        width: f32,
        prefs: &Preferences,
        robot: bool,
        scene: bool,
        open: Option<bool>,
    ) -> Self {
        let layout = responsive_layout(width);
        let inspector_visible = (robot && scene) || open.unwrap_or(layout.show_inspector);
        let docked = scene && inspector_visible && (robot || !layout.inspector_overlay);
        // Leave enough room for playback controls and the camera toolbar.
        let budget = width - 480.;
        let minimum = if robot { 240. } else { 220. };
        let nav_limit = (budget - if docked { minimum } else { 0. }).clamp(160., 440.);
        let nav = if layout.workspace_tabs {
            prefs.nav_width().min(nav_limit)
        } else {
            0.
        };
        let inspector_limit = if robot && layout.inspector_overlay {
            width * 0.55
        } else if layout.inspector_overlay {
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

#[test]
fn robot_inspector_stays_visible_with_field_inspector_closed() {
    let prefs = Preferences::default();
    for width in [640., 1280.] {
        let robot = Panels::resolve(width, &prefs, true, true, Some(false));
        assert!(robot.inspector_visible);
        assert!(robot.inspector > 0. && robot.inspector + robot.nav < width);
        let field = Panels::resolve(width, &prefs, false, true, Some(false));
        assert!(!field.inspector_visible);
    }
}
