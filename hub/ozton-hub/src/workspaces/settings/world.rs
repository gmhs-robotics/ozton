use gpui::{prelude::*, *};

use super::primitives::*;
use crate::{render3d::World, shell::Hub, theme::Palette};

impl Hub {
    pub(super) fn world_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prefs = &self.model.prefs;
        section_block(
            "World lighting",
            Some("The scene lights the field and appears in glossy surfaces."),
            vec![
                setting_row(
                    "Environment",
                    "Flat uses the theme background.",
                    self.settings.highlighted_id == Some("world"),
                    segmented_choices(
                        "world",
                        &[
                            (World::Flat, "Flat"),
                            (World::Gym, "Gym"),
                            (World::Studio, "Studio"),
                            (World::Arena, "Arena"),
                            (World::Daylight, "Daylight"),
                            (World::Sunset, "Sunset"),
                            (World::Violet, "Violet"),
                        ],
                        prefs.world,
                        p,
                        cx,
                        |hub, next| {
                            hub.model.prefs.world = next;
                            hub.save_graphics();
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
