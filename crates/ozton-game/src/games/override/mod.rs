//! 2026-2027 VEX V5 Override field geometry, goals, stacks, maps, and mirroring.

use ozton_math::{
    geometry::{DVec2, Pose},
    path::clearance::Footprint,
    uom::si::f64::{Angle, Length},
};

use crate::{
    Alliance, Field, FieldBoundary, FieldTransform, MotionMap, Perimeter, Setup, Side, Surface,
    SurfaceMap, Wall, pose_from_wall,
};

mod geometry;
mod goals;
pub mod pieces {
    //! Initial Override pieces in field right, forward, up coordinates.

    use crate::catalog::{initial, stack};

    #[derive(Clone, Copy, Debug)]
    pub struct PinPlacement {
        pub center_m: [f64; 2],
        pub yaw_rad: f64,
        pub lying: bool,
        pub variant: u8,
        pub goal: bool,
    }

    #[derive(Clone, Copy, Debug)]
    pub struct CupPlacement {
        pub center_m: [f64; 2],
        pub yaw_rad: f64,
        pub gray_up: bool,
        pub nested_pin_variant: Option<u8>,
    }

    const fn pins() -> [PinPlacement; initial::PINS.len()] {
        let mut placements = [PinPlacement {
            center_m: [0.0; 2],
            yaw_rad: 0.0,
            lying: false,
            variant: 0,
            goal: false,
        }; initial::PINS.len()];
        let mut index = 0;
        while index < placements.len() {
            let (x, y, yaw, lying, variant, goal) = initial::PINS[index];
            assert!(variant >= 0 && variant < stack::PIN_VARIANTS as i64);
            placements[index] = PinPlacement {
                center_m: [x, y],
                yaw_rad: yaw.to_radians(),
                lying,
                variant: variant as u8,
                goal,
            };
            index += 1;
        }
        placements
    }

    const fn cups() -> [CupPlacement; initial::CUPS.len()] {
        let mut placements = [CupPlacement {
            center_m: [0.0; 2],
            yaw_rad: 0.0,
            gray_up: false,
            nested_pin_variant: None,
        }; initial::CUPS.len()];
        let mut index = 0;
        while index < placements.len() {
            let (x, y, yaw, gray_up, variant) = initial::CUPS[index];
            assert!(variant >= -1 && variant < stack::PIN_VARIANTS as i64);
            placements[index] = CupPlacement {
                center_m: [x, y],
                yaw_rad: yaw.to_radians(),
                gray_up,
                nested_pin_variant: if variant == -1 {
                    None
                } else {
                    Some(variant as u8)
                },
            };
            index += 1;
        }
        placements
    }

    pub const PINS: [PinPlacement; initial::PINS.len()] = pins();
    pub const CUPS: [CupPlacement; initial::CUPS.len()] = cups();
}
mod referee {
    //! Referee geometry independent of contact sensing and the physics engine.

    use crate::{Alliance, catalog::referee};

    pub(super) fn autonomous_side(alliance: Alliance, [x, y]: [f64; 2]) -> f64 {
        (x + y)
            * if alliance == Alliance::Blue {
                1.0
            } else {
                -1.0
            }
    }

    pub(super) fn overlaps_shared_area([x, y]: [f64; 2], radius_m: f64) -> bool {
        let margin = core::f64::consts::SQRT_2 * radius_m;
        (x + y).abs() <= referee::AUTON_LINE_M + margin
            || x.abs() + y.abs() <= referee::MIDFIELD_LINE_M + margin
    }
}
pub mod rules {
    //! Published Override robot size limits and autonomous field boundaries.

    use crate::{
        Alliance,
        catalog::{match_timing, referee},
        games::{GameRules, MatchFormat, PhaseDurations, RobotLimits},
    };

    #[derive(Clone, Copy, Debug)]
    pub struct Rules;

    impl Rules {
        pub const STARTING_SPAN_M: f64 = referee::STARTING_SPAN_M;
        pub const TOTAL_MOTOR_LIMIT_W: f64 = referee::TOTAL_MOTOR_LIMIT_W;
        pub const DRIVETRAIN_MOTOR_LIMIT_W: f64 = referee::DRIVETRAIN_MOTOR_LIMIT_W;
    }

    impl GameRules for Rules {
        fn robot_limits(&self) -> RobotLimits {
            RobotLimits {
                starting_span_m: Self::STARTING_SPAN_M,
                horizontal_span_m: referee::HORIZONTAL_SPAN_M,
                height_m: referee::HEIGHT_M,
            }
        }

        fn phase_durations(&self, format: MatchFormat) -> PhaseDurations {
            let (autonomous_s, driver_s) = match format {
                MatchFormat::HeadToHead => (match_timing::AUTONOMOUS_S, match_timing::DRIVER_S),
                MatchFormat::AutonomousSkills => (match_timing::SKILLS_S, 0),
                MatchFormat::DriverSkills => (0, match_timing::SKILLS_S),
            };
            PhaseDurations {
                autonomous_s: autonomous_s as u32,
                driver_s: driver_s as u32,
            }
        }

        fn autonomous_side(&self, alliance: Alliance, point_m: [f64; 2]) -> f64 {
            super::referee::autonomous_side(alliance, point_m)
        }

        fn overlaps_shared_area(&self, point_m: [f64; 2], radius_m: f64) -> bool {
            super::referee::overlaps_shared_area(point_m, radius_m)
        }
    }
}
pub mod scoring {
    //! Override scoring for already observed pieces, robots and contacts.

    use crate::catalog::scoring;

    pub fn half_points(yellow: bool) -> u32 {
        if yellow {
            scoring::YELLOW_HALF_POINTS as u32
        } else {
            scoring::ALLIANCE_HALF_POINTS as u32
        }
    }

    pub fn midfield_points(robots: u32) -> u32 {
        robots * scoring::MIDFIELD_POINTS as u32
    }

    pub fn match_score(halves: u32, yellow_halves: u32, midfield_robots: u32) -> i32 {
        let colored_halves = halves - yellow_halves;
        (colored_halves * half_points(false)
            + yellow_halves * half_points(true)
            + midfield_points(midfield_robots)) as i32
    }

    pub fn autonomous_bonus(red: i32, blue: i32) -> (i32, i32) {
        let winner = scoring::AUTON_BONUS_POINTS as i32;
        let tied = scoring::AUTON_TIE_POINTS as i32;
        match red.cmp(&blue) {
            core::cmp::Ordering::Greater => (winner, 0),
            core::cmp::Ordering::Less => (0, winner),
            core::cmp::Ordering::Equal => (tied, tied),
        }
    }

    pub fn counts_for_autonomous_win_point(halves_at_goal: u32) -> bool {
        halves_at_goal >= scoring::AWP_HALVES_PER_GOAL as u32
    }

    pub fn autonomous_win_point(
        halves: u32,
        goals: u32,
        has_robot: bool,
        touches_wall: bool,
    ) -> bool {
        halves >= scoring::AWP_HALVES as u32
            && goals >= scoring::AWP_GOALS as u32
            && has_robot
            && !touches_wall
    }
}
#[cfg(feature = "simulation")]
pub mod simulation;

pub use geometry::{LoaderId, MIDFIELD_TAPE_POLYGON, StackId, ToggleId};
use goals::GOALS;
pub use goals::{Goal, GoalId, GoalKind};

/// Complete 2026-2027 Override field configuration: perimeter + Match/Skills setup.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverrideField {
    pub perimeter: Perimeter,
    pub setup: Setup,
}

impl OverrideField {
    pub const MATCH_PORTABLE: Self = Self::new(Perimeter::Portable, Setup::Match);
    pub const MATCH_METAL: Self = Self::new(Perimeter::Metal, Setup::Match);
    pub const SKILLS_PORTABLE: Self = Self::new(Perimeter::Portable, Setup::Skills);
    pub const SKILLS_METAL: Self = Self::new(Perimeter::Metal, Setup::Skills);

    pub const fn new(perimeter: Perimeter, setup: Setup) -> Self {
        Self { perimeter, setup }
    }

    pub fn contact_bounds(self) -> Option<FieldBoundary> {
        self.perimeter.contact_bounds()
    }

    /// Only permanent geometry can serve as a range landmark.
    pub fn surface_map(self) -> Option<SurfaceMap> {
        let half = self.contact_bounds()?.half_extents();
        let mut map = self.perimeter.surface_map()?;
        for &goal in self.goals() {
            if (goal.center.abs() + DVec2::splat(Goal::HOUSING_WIDTH.value * 0.5))
                .cmpge(half)
                .any()
            {
                return None;
            }
            let riser = goal.kind.riser_height();
            if riser.value > 0.0 {
                let base = if goal.kind == GoalKind::Neutral {
                    let half = DVec2::splat(Goal::HOUSING_WIDTH.value * 0.5);
                    Surface::rectangle(goal.center - half, goal.center + half, riser)?
                } else {
                    goal.band(Goal::HOUSING_WIDTH, Length::default(), riser)?
                };
                if !map.add(base) {
                    return None;
                }
            }
            if !map.add(goal.band(Goal::UPPER_WIDTH, riser, goal.kind.height())?) {
                return None;
            }
        }
        Some(map)
    }

    pub fn motion_map(self) -> Option<MotionMap> {
        let mut map = MotionMap::new();
        for &goal in self.goals() {
            map.add(goal.footprint()?);
        }
        Some(map)
    }

    pub const fn goals(self) -> &'static [Goal; 9] {
        &GOALS
    }

    pub const fn goal(self, id: GoalId) -> Goal {
        match id {
            GoalId::NorthWest => GOALS[0],
            GoalId::NorthEast => GOALS[1],
            GoalId::WestNorth => GOALS[2],
            GoalId::EastNorth => GOALS[3],
            GoalId::Midfield => GOALS[4],
            GoalId::WestSouth => GOALS[5],
            GoalId::EastSouth => GOALS[6],
            GoalId::SouthWest => GOALS[7],
            GoalId::SouthEast => GOALS[8],
        }
    }

    pub const fn stack(self, id: StackId) -> DVec2 {
        id.position()
    }

    pub const fn toggle(self, id: ToggleId) -> DVec2 {
        id.position()
    }

    pub const fn loader(self, id: LoaderId) -> DVec2 {
        id.position()
    }

    pub fn pose_from_wall(
        self,
        wall: Wall,
        wall_gap: Length,
        cross_gap: Length,
        heading: Angle,
        footprint: Footprint,
    ) -> Option<Pose> {
        pose_from_wall(
            self.contact_bounds()?,
            wall,
            wall_gap,
            cross_gap,
            heading,
            footprint,
        )
    }

    /// Canonical Override mirroring between `(base_alliance, base_side)` and `(target_alliance, target_side)`:
    /// - Opposite alliance -> 180-degree field rotation
    /// - Opposite side -> reflection across the main diagonal `y = x`
    pub const fn transform(
        base_alliance: Alliance,
        base_side: Side,
        target_alliance: Alliance,
        target_side: Side,
    ) -> FieldTransform {
        let same_alliance = matches!(
            (base_alliance, target_alliance),
            (Alliance::Red, Alliance::Red) | (Alliance::Blue, Alliance::Blue)
        );
        let same_side = matches!(
            (base_side, target_side),
            (Side::Left, Side::Left) | (Side::Right, Side::Right)
        );
        match (same_alliance, same_side) {
            (true, true) => FieldTransform::Identity,
            (false, true) => FieldTransform::Rotate180,
            (true, false) => FieldTransform::ReflectDiagonal,
            (false, false) => FieldTransform::ReflectAntiDiagonal,
        }
    }
}

impl Field for OverrideField {
    fn perimeter(&self) -> Perimeter {
        self.perimeter
    }
    fn setup(&self) -> Setup {
        self.setup
    }
    fn surface_map(&self) -> Option<SurfaceMap> {
        OverrideField::surface_map(*self)
    }
    fn motion_map(&self) -> Option<MotionMap> {
        OverrideField::motion_map(*self)
    }
}

impl crate::games::GameField for OverrideField {
    type Rules = rules::Rules;

    fn rules(&self) -> Self::Rules {
        rules::Rules
    }
}

#[test]
fn localization_landmarks_do_not_depend_on_starting_pieces() {
    for perimeter in [Perimeter::Portable, Perimeter::Metal] {
        let map = |setup| OverrideField::new(perimeter, setup).surface_map().unwrap();
        assert_eq!(map(Setup::Match).surfaces(), map(Setup::Skills).surfaces());
    }
}
