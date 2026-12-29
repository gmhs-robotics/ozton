use ozton_simulator::{spec::SolverQuality, SimFidelity};

#[derive(Clone, Copy, Debug, Default, Hash, PartialEq, Eq)]
pub(in crate::sim) enum Preset {
    FastAuton,
    Driving,
    #[default]
    Standard,
    High,
    Ultra,
}

impl Preset {
    pub(super) const ALL: [Self; 5] = [
        Self::FastAuton,
        Self::Driving,
        Self::Standard,
        Self::High,
        Self::Ultra,
    ];

    pub(super) fn name(self) -> &'static str {
        match self {
            Self::FastAuton => "Fast auton",
            Self::Driving => "Driving",
            Self::Standard => "Standard",
            Self::High => "High",
            Self::Ultra => "Ultra",
        }
    }

    pub(in crate::sim) fn options() -> impl Iterator<Item = (Option<Self>, String)> {
        Self::ALL.into_iter().map(|p| (Some(p), p.name().into()))
    }

    pub(in crate::sim) fn physics(self) -> SimFidelity {
        match self {
            Self::FastAuton => SimFidelity::fast_auton(),
            Self::Driving => SimFidelity::driving(),
            Self::Standard => SimFidelity::realistic(),
            Self::High | Self::Ultra => SimFidelity {
                solver_quality: if self == Self::High {
                    SolverQuality::High
                } else {
                    SolverQuality::Ultra
                },
                link_collisions: true,
                extra_contact_pass: self == Self::Ultra,
                extra_stabilization: self == Self::Ultra,
                ..SimFidelity::realistic()
            },
        }
    }

    pub(super) fn matching(f: SimFidelity) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.physics() == f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn physics_presets_round_trip() {
        for p in Preset::ALL {
            let mut q = p.physics();
            assert_eq!(Preset::matching(q), Some(p));
            q.solver_quality = SolverQuality::from_passes(7).unwrap();
            assert_eq!(Preset::matching(q), None);
        }
    }
}
