//! Build-time material catalog with string identities in persisted projects.

use serde::{Deserialize, Deserializer, Serialize, Serializer, de::Error};

macro_rules! material_id {
    ($(#[$attr:meta])* $name:ident) => {
        $(#[$attr])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub struct $name(u8);

        impl $name {
            pub const fn id(self) -> &'static str {
                Self::IDS[self.0 as usize]
            }

            pub fn from_id(id: &str) -> Option<Self> {
                let index = Self::IDS.iter().position(|&candidate| candidate == id)?;
                Some(Self(index as u8))
            }
        }

        impl Default for $name {
            fn default() -> Self {
                Self::DEFAULT
            }
        }

        impl Serialize for $name {
            fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
                serializer.serialize_str(self.id())
            }
        }

        impl<'de> Deserialize<'de> for $name {
            fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
                let id = String::deserialize(deserializer)?;
                Self::from_id(&id)
                    .ok_or_else(|| D::Error::custom(format_args!("unknown material {id:?}")))
            }
        }
    };
}

material_id!(
    /// Surface identity used by the contact solver.
    ContactMaterial
);
material_id!(
    /// Bulk material identity used for CAD mass estimation.
    MaterialKind
);

include!(concat!(env!("OUT_DIR"), "/materials.rs"));

impl ContactMaterial {
    pub fn catalog() -> impl Iterator<Item = Self> {
        (0..Self::IDS.len()).map(|index| Self(index as u8))
    }

    pub(crate) const fn index(self) -> u8 {
        self.0
    }

    pub(crate) const fn from_index(index: u8) -> Self {
        if (index as usize) < Self::IDS.len() {
            Self(index)
        } else {
            Self::DEFAULT
        }
    }
}

impl MaterialKind {
    pub const fn density_kg_m3(self) -> f64 {
        DENSITIES[self.0 as usize]
    }

    pub const fn contact_material(self) -> ContactMaterial {
        ContactMaterial::from_index(SURFACES[self.0 as usize])
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrictionPair {
    pub peak: f64,
    pub sliding: f64,
}

impl FrictionPair {
    pub(crate) fn at_slip(self, slip_mps: f64, peak_slip_mps: f64) -> f64 {
        let ratio = slip_mps.abs() / peak_slip_mps;
        if ratio <= 1. {
            self.peak
        } else {
            self.sliding + (self.peak - self.sliding) * (-SLIP_FALLOFF * (ratio - 1.)).exp()
        }
    }
}

/// Resolve an unordered contact pair from the table computed at build time.
pub const fn friction_between(a: ContactMaterial, b: ContactMaterial) -> FrictionPair {
    FRICTION[a.0 as usize][b.0 as usize]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toggle_and_flex_use_measured_contact() {
        use crate::engineering::surfaces;
        assert_eq!(surfaces::TOGGLE, ContactMaterial::ABS);
        assert_eq!(surfaces::FLEX, ContactMaterial::SILICONE);
        let pair = friction_between(surfaces::TOGGLE, surfaces::FLEX);
        assert_eq!((pair.peak, pair.sliding), (1.5, 1.2));
    }

    #[test]
    fn measured_breakaway_is_specific_to_the_unordered_pair() {
        assert_eq!(
            friction_between(ContactMaterial::OMNIWHEEL_RUBBER, ContactMaterial::EVA_FOAM).peak,
            0.7137
        );
        assert_eq!(
            friction_between(ContactMaterial::EVA_FOAM, ContactMaterial::OMNIWHEEL_RUBBER).peak,
            0.7137
        );
        assert_eq!(
            friction_between(ContactMaterial::TRACTION_RUBBER, ContactMaterial::EVA_FOAM).peak,
            0.65
        );
        assert_eq!(
            friction_between(ContactMaterial::TRACTION_RUBBER, ContactMaterial::ACRYLIC).peak,
            0.65
        );
        assert_eq!(
            friction_between(ContactMaterial::ACRYLIC, ContactMaterial::OMNIWHEEL_RUBBER).peak,
            0.70
        );
        assert!(
            friction_between(
                ContactMaterial::TRACTION_RUBBER,
                ContactMaterial::OMNIWHEEL_RUBBER
            )
            .peak
                > 0.7137
        );
    }

    #[test]
    fn unknown_pairs_mix_symmetrically_and_remain_passive() {
        for index in 0..ContactMaterial::IDS.len() {
            let a = ContactMaterial::from_index(index as u8);
            assert_eq!(ContactMaterial::from_id(a.id()), Some(a));
            for index in 0..ContactMaterial::IDS.len() {
                let b = ContactMaterial::from_index(index as u8);
                let pair = friction_between(a, b);
                assert_eq!(pair, friction_between(b, a));
                assert!(pair.peak >= pair.sliding && pair.sliding > 0.);
            }
        }
        assert_eq!(
            friction_between(ContactMaterial::ACETAL, ContactMaterial::ALUMINUM).peak,
            (0.25_f64 * 0.55).sqrt()
        );
    }
}
