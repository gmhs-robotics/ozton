use crate::shell::Hub;

#[derive(Clone, Copy)]
pub(crate) enum PreferenceCommand {
    ReopenProject,
    ClearRecentProjects,
    ResetPanelSizes,
    Projection(bool),
    PreviewField,
    HighQuality,
    SurfaceDetail,
    Reflections,
    Shadows,
    FullCad,
    RenderStats,
}

impl PreferenceCommand {
    pub(crate) const PALETTE: &'static [(&'static str, Self)] = &[
        (
            "Toggle reopening the last project on launch",
            Self::ReopenProject,
        ),
        ("Clear recent projects", Self::ClearRecentProjects),
        ("Reset workspace panel sizes", Self::ResetPanelSizes),
        ("Set default camera to orthographic", Self::Projection(true)),
        ("Set default camera to perspective", Self::Projection(false)),
        ("Toggle field in Robot preview", Self::PreviewField),
        ("Toggle high quality lighting", Self::HighQuality),
        ("Toggle surface detail textures", Self::SurfaceDetail),
        ("Toggle rendering reflections", Self::Reflections),
        ("Toggle rendering shadows", Self::Shadows),
        ("Toggle full CAD geometry", Self::FullCad),
        ("Toggle render statistics", Self::RenderStats),
    ];

    pub(crate) fn enabled(self, hub: &Hub) -> bool {
        let prefs = &hub.model.prefs;
        match self {
            Self::ClearRecentProjects => !prefs.recent.is_empty(),
            Self::ResetPanelSizes => {
                prefs.nav_width.is_some()
                    || prefs.inspector_width.is_some()
                    || prefs.robot_inspector_width.is_some()
                    || prefs.terminal_height.is_some()
                    || prefs.split_ratio.is_some()
            }
            _ => true,
        }
    }
}

impl Hub {
    pub(crate) fn dispatch_preference(&mut self, command: PreferenceCommand) {
        self.dispatch_view_preference(command, self.model.page == crate::shell::Page::Field);
    }

    pub(crate) fn dispatch_view_preference(&mut self, command: PreferenceCommand, field: bool) {
        use PreferenceCommand as P;
        let effects = if field {
            self.model.field.effects
        } else {
            self.model.preview.effects
        };

        let prefs = &mut self.model.prefs;
        match command {
            P::ReopenProject => prefs.reopen_last_project = Some(!prefs.reopen_last_project()),
            P::ClearRecentProjects => {
                prefs.recent.clear();
                self.model.succeed("Cleared recent projects");
            }
            P::ResetPanelSizes => {
                prefs.reset_layout();
                self.model.succeed("Workspace panel sizes reset");
            }
            viewport => {
                match viewport {
                    P::Projection(orthographic) => prefs.default_orthographic = Some(orthographic),
                    P::PreviewField => prefs.show_preview_field = Some(!prefs.show_preview_field()),
                    P::HighQuality => {
                        prefs.render_high_quality = Some(!prefs.render_high_quality())
                    }
                    P::SurfaceDetail => prefs.render_detail = Some(!effects.detail),
                    P::Reflections => prefs.render_reflections = Some(!effects.reflections),
                    P::Shadows => prefs.render_shadows = Some(!effects.shadows),
                    P::FullCad => prefs.render_full_cad = Some(!prefs.render_full_cad()),
                    P::RenderStats => prefs.show_render_stats = Some(!prefs.show_render_stats()),
                    P::ReopenProject | P::ClearRecentProjects | P::ResetPanelSizes => {
                        unreachable!()
                    }
                }
                self.model
                    .apply_viewport_prefs(matches!(viewport, P::Projection(_)));
                self.mark_all_viewports_dirty();
            }
        }
        self.model.persist_preferences();
    }
}
