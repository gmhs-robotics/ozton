//! Surface materials for contact friction. This is independent of bulk density and inertia.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ContactMaterial {
    #[default]
    Aluminum,
    Steel,
    Acetal,
    Nylon,
    Polycarbonate,
    Acrylic,
    FieldPlastic,
    EvaFoam,
    OmniwheelRubber,
    TractionRubber,
}

impl ContactMaterial {
    pub(crate) const ALL: [Self; 10] = [
        Self::Aluminum,
        Self::Steel,
        Self::Acetal,
        Self::Nylon,
        Self::Polycarbonate,
        Self::Acrylic,
        Self::FieldPlastic,
        Self::EvaFoam,
        Self::OmniwheelRubber,
        Self::TractionRubber,
    ];

    // Estimated self-contact reference values for dry surfaces.
    // These are priors for mixing, not measurements of a particular VEX part.
    const fn reference(self) -> FrictionPair {
        let (peak, sliding) = match self {
            Self::Aluminum => (0.55, 0.40),
            Self::Steel => (0.60, 0.45),
            Self::Acetal => (0.25, 0.18),
            Self::Nylon => (0.35, 0.25),
            Self::Polycarbonate => (0.40, 0.30),
            Self::Acrylic => (0.40, 0.30),
            Self::FieldPlastic => (0.48, 0.38),
            Self::EvaFoam => (0.75, 0.64),
            Self::OmniwheelRubber => (0.75, 0.64),
            Self::TractionRubber => (0.95, 0.81),
        };
        FrictionPair { peak, sliding }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrictionPair {
    pub peak: f64,
    pub sliding: f64,
}

pub(crate) const DEFAULT_PEAK_SLIP_MPS: f64 = 0.06;

impl FrictionPair {
    pub(crate) fn at_slip(self, slip_mps: f64, peak_slip_mps: f64) -> f64 {
        let ratio = slip_mps.abs() / peak_slip_mps;
        if ratio <= 1. {
            self.peak
        } else {
            self.sliding + (self.peak - self.sliding) * (-0.9 * (ratio - 1.)).exp()
        }
    }
}

// No separate sliding measurements are established for these entries.
const fn with_estimated_sliding(peak: f64) -> FrictionPair {
    FrictionPair {
        peak,
        sliding: peak * (6. / 7.),
    }
}

const PAIR_OVERRIDES: &[(ContactMaterial, ContactMaterial, FrictionPair)] = {
    use ContactMaterial::*;
    &[
        // Breakaway incline tests with four 4-inch omniwheels.
        // https://www.vexforum.com/t/anyone-have-friction-coefficient-of-vex-wheels/19261/19
        (OmniwheelRubber, EvaFoam, with_estimated_sliding(0.7137)),
        // Effective longitudinal grip from locked-wheel pull tests. Plexiglass is acrylic.
        // https://www.vexforum.com/t/omni-wheel-vs-mecanum/48151/13
        (TractionRubber, EvaFoam, with_estimated_sliding(0.65)),
        (TractionRubber, Acrylic, with_estimated_sliding(0.65)),
        (OmniwheelRubber, Acrylic, with_estimated_sliding(0.70)),
    ]
};

/// Resolve an unordered contact pair. Exact entries take priority over the geometric
/// mean of the materials' reference coefficients (the combination rule used by Box2D).
pub fn friction_between(a: ContactMaterial, b: ContactMaterial) -> FrictionPair {
    for &(first, second, friction) in PAIR_OVERRIDES {
        if (a == first && b == second) || (a == second && b == first) {
            return friction;
        }
    }
    let (a, b) = (a.reference(), b.reference());
    FrictionPair {
        peak: (a.peak * b.peak).sqrt(),
        sliding: (a.sliding * b.sliding).sqrt(),
    }
}

#[cfg(test)]
mod tests {
    use ContactMaterial::*;

    use super::*;

    #[test]
    fn measured_breakaway_is_specific_to_the_unordered_pair() {
        assert_eq!(friction_between(OmniwheelRubber, EvaFoam).peak, 0.7137);
        assert_eq!(friction_between(EvaFoam, OmniwheelRubber).peak, 0.7137);
        assert_eq!(friction_between(TractionRubber, EvaFoam).peak, 0.65);
        assert_eq!(friction_between(TractionRubber, Acrylic).peak, 0.65);
        assert_eq!(friction_between(Acrylic, OmniwheelRubber).peak, 0.70);
        assert!(friction_between(TractionRubber, OmniwheelRubber).peak > 0.7137);
    }

    #[test]
    fn unknown_pairs_mix_symmetrically_and_remain_passive() {
        for (index, a) in ContactMaterial::ALL.into_iter().enumerate() {
            assert_eq!(a as usize, index);
            for b in ContactMaterial::ALL {
                let pair = friction_between(a, b);
                assert_eq!(pair, friction_between(b, a));
                assert!(pair.peak >= pair.sliding && pair.sliding > 0.);
            }
        }
        assert_eq!(
            friction_between(Acetal, Aluminum).peak,
            (0.25_f64 * 0.55).sqrt()
        );
    }
}
