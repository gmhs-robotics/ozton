use std::{path::PathBuf, sync::Arc};

use gpui::{prelude::*, *};

use super::primitives::*;
use crate::{render3d::World, shell::Hub, theme::Palette};

impl Hub {
    pub(crate) fn restore_panorama(&mut self, cx: &mut Context<Self>) {
        if self.model.prefs.world == World::Panorama {
            if let Some(path) = self.model.prefs.panorama.clone() {
                self.load_panorama(path, cx);
            }
        }
    }

    pub(super) fn cancel_panorama(&mut self) {
        self.appearance.loading_world = None;
        self.scenes.panorama = None;
    }

    fn load_panorama(&mut self, path: PathBuf, cx: &mut Context<Self>) {
        self.appearance.loading_world = Some(path.clone());
        let work = cx.background_executor().spawn(async move {
            let result = ozton_graphics::Panorama::open(&path);
            (path, result)
        });
        cx.spawn(async move |hub, cx| {
            let (path, result) = work.await;
            let _ = hub.update(cx, |hub, cx| {
                if hub.appearance.loading_world.as_ref() != Some(&path) {
                    return;
                }
                hub.appearance.loading_world = None;
                match result {
                    Ok(map) => {
                        hub.scenes.panorama = Some(Arc::new(map));
                        hub.model.prefs.world = World::Panorama;
                        hub.model.prefs.panorama = Some(path);
                        hub.save_graphics();
                    }
                    Err(e) => {
                        hub.model.fail(format!("Could not load HDRI. {e}"));
                        if hub.scenes.panorama.is_none() && hub.model.prefs.world == World::Panorama
                        {
                            hub.model.prefs.world = World::Studio;
                            hub.save_graphics();
                        }
                    }
                }
                cx.notify();
            });
        })
        .detach();
    }

    pub(super) fn world_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prefs = &self.model.prefs;
        let loading = self.appearance.loading_world.is_some();
        let description = if loading {
            "Loading panorama…"
        } else if prefs.world == World::Panorama {
            prefs
                .panorama
                .as_deref()
                .and_then(|path| path.file_name()?.to_str())
                .unwrap_or("Custom panorama")
        } else {
            "Choose a 2:1 Radiance .hdr panorama up to 4096 × 2048."
        };
        section_block(
            "World lighting",
            Some("High mode also uses the environment for shading and reflections."),
            vec![
                setting_row(
                    "Environment",
                    "Flat uses the theme background.",
                    self.settings.highlighted_id == Some("world"),
                    segmented_choices(
                        "world",
                        &[
                            (World::Flat, "Flat"),
                            (World::Studio, "Studio"),
                            (World::Daylight, "Daylight"),
                            (World::Sunset, "Sunset"),
                        ],
                        prefs.world,
                        p,
                        cx,
                        |hub, next| {
                            hub.cancel_panorama();
                            hub.model.prefs.world = next;
                            hub.model.prefs.panorama = None;
                            hub.save_graphics();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Custom HDRI",
                    description,
                    false,
                    outline_btn(
                        "load-hdri",
                        None,
                        "Choose file…",
                        !loading,
                        p,
                        cx,
                        |hub, _, cx| {
                            if let Some(path) = rfd::FileDialog::new()
                                .add_filter("Radiance HDR", &["hdr"])
                                .pick_file()
                            {
                                hub.load_panorama(path, cx);
                            }
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Exposure",
                    "Adjust brightness in stops.",
                    false,
                    stepper_control(
                        "exposure",
                        format!("{:+} EV", prefs.exposure),
                        prefs.exposure > -4,
                        prefs.exposure < 4,
                        prefs.exposure != 0,
                        p,
                        cx,
                        |hub| hub.adjust_exposure(-1),
                        |hub| hub.adjust_exposure(1),
                        |hub| hub.adjust_exposure(0),
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        )
    }

    fn adjust_exposure(&mut self, delta: i8) {
        let exposure = &mut self.model.prefs.exposure;
        *exposure = if delta == 0 {
            0
        } else {
            exposure.saturating_add(delta).clamp(-4, 4)
        };
        self.save_graphics();
    }
}
