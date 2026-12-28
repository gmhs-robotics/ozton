use gpui::{prelude::*, *};
#[cfg(any(target_os = "linux", target_os = "freebsd"))]
use ozton_graphics::SyncMode;
use ozton_graphics::{Scaling, ShadowSize};

use super::{primitives::*, PreferenceCommand as Pref};
use crate::{shell::Hub, theme::Palette};

impl Hub {
    pub(super) fn save_graphics(&mut self) {
        self.model.apply_viewport_prefs(false);
        self.mark_all_viewports_dirty();
        self.model.persist_preferences();
    }

    pub(super) fn graphics_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prefs = &self.model.prefs;
        let g = prefs.graphics;
        let hi = self.settings.highlighted_id;
        let switch = |id: &'static str, value, cmd| {
            toggle_switch(id, value, true, cx, move |hub, _, _| {
                hub.dispatch_preference(cmd)
            })
        };
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let adapter = {
            let name = gpui_renderer_wgpu::shared_texture::shared_device().map_or_else(
                || "Unknown".to_owned(),
                |(device, _)| device.adapter_info().name,
            );
            setting_row(
                "Prefer discrete GPU",
                format!("Active GPU · {name}. Restart Hub to change the preference."),
                false,
                toggle_switch(
                    "prefer-discrete",
                    g.prefer_discrete,
                    true,
                    cx,
                    |hub, _, _| {
                        let graphics = &mut hub.model.prefs.graphics;
                        graphics.prefer_discrete = !graphics.prefer_discrete;
                        hub.model.persist_preferences();
                    },
                ),
                p,
            )
            .into_any_element()
        };
        let limit = setting_row(
            "Frame limit",
            "Maximum new scene frames per second. Lower the limit to reduce power use.",
            hi == Some("graphics"),
            segmented_choices(
                "fps",
                &[
                    (30, "30"),
                    (40, "40"),
                    (60, "60"),
                    (90, "90"),
                    (120, "120"),
                    (0, "Off"),
                ],
                g.fps,
                p,
                cx,
                |hub, next| {
                    hub.model.prefs.graphics.fps = next;
                    hub.save_graphics();
                },
            ),
            p,
        )
        .into_any_element();
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let sync = setting_row(
            "VSync",
            "Adaptive allows tearing on late frames. The compositor may enforce synchronization.",
            false,
            segmented_choices(
                "sync",
                &[
                    (SyncMode::On, "On"),
                    (SyncMode::Adaptive, "Adaptive"),
                    (SyncMode::Off, "Off"),
                ],
                g.sync,
                p,
                cx,
                |hub, next| {
                    hub.model.prefs.graphics.sync = next;
                    hub.save_graphics();
                },
            ),
            p,
        )
        .into_any_element();
        let scaling = setting_row(
            "AMD FSR 1",
            "Reconstruct lower-resolution frames on any GPU. Native skips upscaling.",
            false,
            segmented_choices(
                "scaling",
                &[
                    (Scaling::Native, "Native"),
                    (Scaling::Quality, "Quality"),
                    (Scaling::Balanced, "Balanced"),
                    (Scaling::Performance, "Performance"),
                ],
                g.scaling,
                p,
                cx,
                |hub, next| {
                    hub.model.prefs.graphics.scaling = next;
                    hub.save_graphics();
                },
            ),
            p,
        )
        .into_any_element();
        let statistics = setting_row(
            "Render statistics",
            "Show scene cadence, worker time, render size and geometry counts.",
            false,
            switch("stats", prefs.show_render_stats(), Pref::RenderStats),
            p,
        )
        .into_any_element();
        let display = section_block(
            "Display",
            Some("Applies to all open viewports. Physics and controller input run independently."),
            vec![
                #[cfg(any(target_os = "linux", target_os = "freebsd"))]
                adapter,
                limit,
                #[cfg(any(target_os = "linux", target_os = "freebsd"))]
                sync,
                scaling,
                statistics,
            ],
            p,
        );

        let detail = section_block(
            "Realtime graphics",
            Some("Use Field → Export → Render MP4 in Blender."),
            vec![
                setting_row(
                    "4× MSAA",
                    "Smooth geometry edges before upscaling.",
                    hi == Some("graphics-detail"),
                    toggle_switch("msaa", g.msaa, true, cx, |hub, _, _| {
                        let g = &mut hub.model.prefs.graphics;
                        g.msaa = !g.msaa;
                        hub.save_graphics();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Surface detail",
                    "Show material texture and grain.",
                    false,
                    switch("grain", prefs.render_detail(), Pref::SurfaceDetail),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Reflections",
                    "Reflect visible objects and the environment on glossy surfaces.",
                    false,
                    switch("reflections", prefs.render_reflections(), Pref::Reflections),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Ambient occlusion",
                    "Shade corners and contact points using scene depth.",
                    false,
                    toggle_switch("occlusion", g.occlusion, true, cx, |hub, _, _| {
                        hub.model.prefs.graphics.occlusion = !hub.model.prefs.graphics.occlusion;
                        hub.save_graphics();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Shadows",
                    "Cast directional shadows from field objects and robot parts.",
                    false,
                    switch("shadows", prefs.render_shadows(), Pref::Shadows),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Shadow resolution",
                    "Higher resolutions preserve fine details and use more GPU memory.",
                    false,
                    segmented_choices(
                        "shadow-size",
                        &[
                            (ShadowSize::Low, "1024"),
                            (ShadowSize::High, "2048"),
                            (ShadowSize::Ultra, "4096"),
                        ],
                        g.shadow_size,
                        p,
                        cx,
                        |hub, next| {
                            hub.model.prefs.graphics.shadow_size = next;
                            hub.save_graphics();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Full CAD geometry",
                    "Keep every triangle even on distant parts.",
                    false,
                    switch("full-cad", prefs.render_full_cad(), Pref::FullCad),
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
            .child(display)
            .child(detail)
    }
}
