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

    pub const fn index(self) -> u8 {
        self.0
    }

    pub const fn from_index(index: u8) -> Self {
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
    pub fn at_slip(self, slip_mps: f64, peak_slip_mps: f64) -> f64 {
        let ratio = slip_mps.abs() / peak_slip_mps;
        if ratio <= 1. {
            self.peak
        } else {
            self.sliding + (self.peak - self.sliding) * libm::exp(-SLIP_FALLOFF * (ratio - 1.))
        }
    }
}

/// Resolve an unordered contact pair from the table computed at build time.
pub const fn friction_between(a: ContactMaterial, b: ContactMaterial) -> FrictionPair {
    FRICTION[a.0 as usize][b.0 as usize]
}
