use serde::{Deserialize, Serialize};

use super::{hs, hs_v2, standard};
use crate::{CadGearMeta, GearSeries, MaterialKind, engineering::gear, spec::INCH_M};

/// VEX spur gears use 24 teeth per inch of pitch diameter.
const MODULE_M: f64 = INCH_M / gear::DIAMETRAL_PITCH_PER_IN;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SpurGear {
    pub series: GearSeries,
    pub teeth: u16,
}

impl SpurGear {
    pub fn by_sku(sku: &str) -> Option<Self> {
        for (series, sizes) in [
            (GearSeries::HighStrengthV2, hs_v2::SIZES),
            (GearSeries::HighStrength, hs::SIZES),
            (GearSeries::LowStrength, standard::SIZES),
        ] {
            if let Some(&(_, teeth)) = sizes.iter().find(|(id, _)| *id == sku) {
                return Some(Self { series, teeth });
            }
        }
        None
    }

    pub fn known_teeth(teeth: u16) -> bool {
        standard::SIZES
            .iter()
            .chain(hs::SIZES)
            .chain(hs_v2::SIZES)
            .any(|&(_, n)| n == teeth)
    }

    pub(super) fn valid(self) -> bool {
        self.teeth > 0
            && (self.series != GearSeries::HighStrengthV2
                || hs_v2::SIZES.iter().any(|&(_, n)| n == self.teeth))
    }

    pub(super) fn from_cad(part: &CadGearMeta) -> Self {
        // Older bundles recorded both generations as high_strength.
        if part.series == GearSeries::HighStrength
            && let Some(size) = part
                .name
                .rsplit('/')
                .next()
                .unwrap_or_default()
                .split(|c: char| !c.is_ascii_digit() && c != '-')
                .find_map(Self::by_sku)
            && size.teeth == part.teeth
        {
            return size;
        }
        Self {
            series: part.series,
            teeth: part.teeth,
        }
    }

    pub fn pitch_radius_m(self) -> f64 {
        f64::from(self.teeth) * MODULE_M * 0.5
    }

    pub fn outside_diameter_m(self) -> f64 {
        (f64::from(self.teeth) + 2.) * MODULE_M
    }

    pub fn face_width_m(self) -> f64 {
        match self.series {
            GearSeries::HighStrength => hs::FACE_WIDTH_M,
            GearSeries::HighStrengthV2 => hs_v2::FACE_WIDTH_M,
            GearSeries::LowStrength => standard::FACE_WIDTH_M,
        }
    }

    pub fn material(self) -> MaterialKind {
        match self.series {
            GearSeries::HighStrength => hs::material(self.teeth),
            GearSeries::HighStrengthV2 => hs_v2::material(self.teeth),
            GearSeries::LowStrength => standard::material(self.teeth),
        }
    }

    /// Approximate web fill only when no mesh or CAD volume is available.
    pub fn fallback_volume_m3(self) -> f64 {
        const WEB_FILL: f64 = gear::WEB_FILL;
        std::f64::consts::PI * self.pitch_radius_m().powi(2) * self.face_width_m() * WEB_FILL
    }
}

pub fn fallback_mass_kg(series: GearSeries, teeth: u16) -> f64 {
    let gear = SpurGear { series, teeth };
    gear.fallback_volume_m3() * gear.material().density_kg_m3()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::gear::Gear;

    #[test]
    fn pitch_clearance_scales_with_tooth_count() {
        let mut gear = Gear {
            size: SpurGear::by_sku("276-7572"),
            backlash_m: Some(0.000127),
            ..Default::default()
        };
        assert!((gear.angular_clearance().unwrap() - 0.01).abs() < 1e-12);
        gear.size = SpurGear::by_sku("276-7573");
        assert!((gear.angular_clearance().unwrap() - 0.005).abs() < 1e-12);
        gear.backlash_rad = 0.1;
        assert_eq!(gear.angular_clearance(), None);
        gear.size = None;
        gear.backlash_rad = 0.;
        assert_eq!(gear.angular_clearance(), None);
    }
}
