use ozton_graphics::{Scaling, ShadowSize, SyncMode};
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
    pub fps: u16,
    pub sync: SyncMode,
    pub scaling: Scaling,
    pub msaa: bool,
    pub shadow_size: ShadowSize,
}

impl Default for Graphics {
    fn default() -> Self {
        Self {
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
    pub high_quality: bool,
    pub detail: bool,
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
        let high = self.render_high_quality();
        Effects {
            high_quality: high,
            detail: high && self.render_detail(),
            reflections: high && self.render_reflections(),
            shadows: high && self.render_shadows(),
            full_cad: high && self.render_full_cad(),
            msaa: high && self.graphics.msaa,
            scaling: self.graphics.scaling,
            shadow_size: self.graphics.shadow_size,
            world: self.world,
            exposure: self.exposure.clamp(-4, 4),
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::app::preferences::Preferences;
    #[test]
    fn low_preserves_high_settings() -> Result<(), serde_json::Error> {
        let mut p: Preferences = serde_json::from_str(
            r#"{"render_high_quality":true,"render_detail":false,"render_full_cad":true}"#,
        )?;
        let high = p.effects();
        assert!(high.shadows && high.msaa && high.full_cad && !high.detail);
        p.render_high_quality = Some(false);
        let low = p.effects();
        assert!(!low.msaa && !low.detail && !low.shadows && !low.full_cad && !low.reflections);
        p.render_high_quality = Some(true);
        assert!(high == p.effects());
        Ok(())
    }
}
