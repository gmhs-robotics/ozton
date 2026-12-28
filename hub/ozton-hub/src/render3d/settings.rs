use ozton_graphics::{Scaling, ShadowSize, SyncMode};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub(crate) enum World {
    Flat,
    #[default]
    #[serde(alias = "Panorama")]
    Studio,
    Daylight,
    Sunset,
}

impl World {
    /// One direction drives the sky disk, direct lighting and shadow projection.
    pub fn key_light(self) -> glam::Vec3 {
        match self {
            Self::Sunset => glam::vec3(-0.86, 0.38, -0.34),
            Self::Daylight => glam::vec3(0.44, 0.86, 0.26),
            Self::Studio | Self::Flat => glam::vec3(-0.52, 0.78, 0.36),
        }
        .normalize()
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct Graphics {
    pub prefer_discrete: bool,
    pub occlusion: bool,
    pub fps: u16,
    pub sync: SyncMode,
    pub scaling: Scaling,
    pub msaa: bool,
    pub shadow_size: ShadowSize,
}

impl Default for Graphics {
    fn default() -> Self {
        Self {
            prefer_discrete: true,
            occlusion: true,
            fps: 60,
            sync: SyncMode::On,
            scaling: Scaling::Native,
            msaa: true,
            shadow_size: ShadowSize::High,
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct Effects {
    pub detail: bool,
    pub occlusion: bool,
    pub reflections: bool,
    pub shadows: bool,
    pub full_cad: bool,
    pub msaa: bool,
    pub scaling: Scaling,
    pub shadow_size: ShadowSize,
    pub(crate) world: World,
    pub exposure: i8,
}

impl crate::app::preferences::Preferences {
    pub(crate) fn effects(&self) -> Effects {
        Effects {
            detail: self.render_detail(),
            occlusion: self.graphics.occlusion,
            reflections: self.render_reflections(),
            shadows: self.render_shadows(),
            full_cad: self.render_full_cad(),
            msaa: self.graphics.msaa,
            scaling: self.graphics.scaling,
            shadow_size: self.graphics.shadow_size,
            world: self.world,
            exposure: self.exposure.clamp(-4, 4),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::preferences::Preferences;

    #[test]
    fn migrate_graphics_without_resetting_device_preferences() -> Result<(), serde_json::Error> {
        let prefs: Preferences = serde_json::from_str(
            r#"{"world":"Panorama","graphics":{"fps":90,"scaling":"Quality","samples":128,"prefer_discrete":false}}"#,
        )?;
        let fx = prefs.effects();
        assert_eq!(fx.world, World::Studio);
        assert!(fx.shadows && fx.detail && fx.reflections && fx.msaa && fx.occlusion);
        assert_eq!(fx.scaling, Scaling::Quality);
        assert_eq!(prefs.graphics.fps, 90);
        assert!(!prefs.graphics.prefer_discrete);
        Ok(())
    }
}
