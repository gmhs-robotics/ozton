//! Per-viewport visual aids. The empty set keeps the scene and scoring intact.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Gizmos {
    pub outline: bool,
    pub collisions: bool,
    pub centers: bool,
    pub placement: bool,
    pub start: bool,
    pub estimate: bool,
    pub velocity: bool,
    pub uncertainty: bool,
    pub candidate: bool,
    pub particles: bool,
    pub ranges: bool,
    pub reference: bool,
    pub layers: [bool; 5],
    pub full_trail: bool,
    pub future: bool,
    pub judgments: bool,
    pub labels: bool,
    pub controls: bool,
    pub cube: bool,
    pub grid: bool,
}

impl Gizmos {
    pub fn simulation() -> Self {
        Self {
            outline: true,
            placement: true,
            controls: true,
            cube: true,
            grid: true,
            ..Self::default()
        }
    }

    pub fn replay() -> Self {
        Self {
            start: true,
            layers: [true, false, false, false, false],
            reference: true,
            ..Self::simulation()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::replay::Replay;

    #[test]
    fn hiding_gizmos_preserves_choices_and_game_scoring() {
        let mut view = Replay::default();
        view.gizmos = Gizmos::simulation();
        view.gizmos.outline = false;
        view.gizmos.collisions = true;
        let chosen = view.gizmos();
        view.show_gizmos = false;
        assert_eq!(view.gizmos(), Gizmos::default());
        assert!(view.scoring);
        view.reset_simulation();
        view.show_gizmos = true;
        assert_eq!(view.gizmos(), chosen);
        assert!(!view.gizmos().outline && view.gizmos().collisions);
    }
}
