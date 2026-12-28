use ozton_graphics::{Scaling, SyncMode};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub(crate) enum World {
    Flat,
    #[default]
    Studio,
    Daylight,
    Sunset,
    Panorama,
}

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct Graphics {
    pub prefer_discrete: bool,
    pub fps: u16,
    pub sync: SyncMode,
    pub scaling: Scaling,
    pub paths: u32,
    pub bounces: u32,
    pub samples: u32,
}

impl Default for Graphics {
    fn default() -> Self {
        Self {
            prefer_discrete: true,
            fps: 60,
            sync: SyncMode::On,
            scaling: Scaling::Native,
            paths: 1,
            bounces: 2,
            samples: 64,
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct Effects {
    pub high_quality: bool,
    pub detail: bool,
    pub reflections: bool,
    pub shadows: bool,
    pub full_cad: bool,
    pub paths: u32,
    pub bounces: u32,
    pub scaling: Scaling,
    pub samples: u32,
    pub(crate) world: World,
    pub exposure: i8,
}

impl Effects {
    pub(super) fn use_raster(&mut self) {
        self.high_quality = false;
        self.detail = false;
        self.reflections = false;
        self.shadows = false;
        self.full_cad = false;
    }
}

impl crate::app::preferences::Preferences {
    pub(crate) fn effects(&self) -> Effects {
        let high = self.render_high_quality();
        Effects {
            high_quality: high,
            detail: high && self.render_detail(),
            reflections: high && self.render_reflections(),
            shadows: high && self.render_shadows(),
            full_cad: high && self.render_full_cad(),
            paths: self.graphics.paths.clamp(1, 4),
            bounces: self.graphics.bounces.clamp(1, 4),
            scaling: self.graphics.scaling,
            samples: self.graphics.samples.clamp(4, 256),
            world: self.world,
            exposure: self.exposure.clamp(-4, 4),
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::app::preferences::Preferences;
    #[test]
    fn migrate_raster_preferences() -> Result<(), serde_json::Error> {
        let p: Preferences = serde_json::from_str(
            r#"{"graphics":{"msaa":false,"shadow_size":"Ultra","fps":40},"render_high_quality":true}"#,
        )?;
        let fx = p.effects();
        assert!(fx.high_quality && p.graphics.prefer_discrete);
        assert_eq!(
            (p.graphics.fps, fx.paths, fx.bounces, fx.samples),
            (40, 1, 2, 64)
        );
        Ok(())
    }

    #[test]
    fn low_preserves_high_settings() -> Result<(), serde_json::Error> {
        let mut p: Preferences = serde_json::from_str(
            r#"{"render_high_quality":true,"render_detail":false,"render_full_cad":true}"#,
        )?;
        let high = p.effects();
        assert!(high.shadows && high.high_quality && high.full_cad && !high.detail);
        p.render_high_quality = Some(false);
        let low = p.effects();
        assert!(
            !low.high_quality && !low.detail && !low.shadows && !low.full_cad && !low.reflections
        );
        p.render_high_quality = Some(true);
        assert!(high == p.effects());
        Ok(())
    }
}
