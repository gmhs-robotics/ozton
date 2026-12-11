//! Nominal fixed goal housings from the 2026–2027 Override manual, Appendix A.

use ozton_math::{
    geometry::{DVec2, Pose, rotation, wrap_heading},
    qty,
    uom::si::f64::{Angle, Length},
};

use super::{Alliance, Field, MotionMap, Surface, SurfaceMap};

/// A VEX V5 Override match or Robot Skills field layout.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OverrideLayout {
    Match,
    Skills,
}

pub const OVERRIDE: OverrideLayout = OverrideLayout::Match;
pub const OVERRIDE_SKILLS: OverrideLayout = OverrideLayout::Skills;

/// Complete seasonal field presets: layout and physical perimeter together.
#[derive(Clone, Copy, Debug)]
pub struct OverrideField {
    pub layout: OverrideLayout,
    pub perimeter: Field,
}

impl OverrideField {
    pub const MATCH_PORTABLE: Self = Self {
        layout: OVERRIDE,
        perimeter: Field::PORTABLE,
    };
    pub const MATCH_METAL: Self = Self {
        layout: OVERRIDE,
        perimeter: Field::METAL,
    };
    pub const SKILLS_PORTABLE: Self = Self {
        layout: OVERRIDE_SKILLS,
        perimeter: Field::PORTABLE,
    };
    pub const SKILLS_METAL: Self = Self {
        layout: OVERRIDE_SKILLS,
        perimeter: Field::METAL,
    };

    pub fn surface_map(self) -> Option<SurfaceMap> {
        self.layout.surface_map(self.perimeter)
    }

    pub fn contact_bounds(self) -> Option<super::FieldBoundary> {
        self.perimeter.contact_bounds()
    }

    pub fn motion_map(self) -> Option<MotionMap> {
        self.layout.motion_map()
    }

    /// All surveyed goal housings belonging to this premade field description.
    pub const fn goals(self) -> &'static [Goal; 9] {
        self.layout.goals()
    }

    /// A surveyed goal selected by its stable field-relative identity.
    pub const fn goal(self, id: GoalId) -> Goal {
        self.layout.goal(id)
    }

    /// Nominal starting field geometry, including the initial scoring objects.
    #[cfg(not(target_os = "vexos"))]
    pub fn initial_motion_map(self) -> Option<MotionMap> {
        self.layout.initial_motion_map()
    }

    /// Initial field geometry with only the selected goal housing removed for contact.
    #[cfg(not(target_os = "vexos"))]
    pub fn initial_motion_map_for_docking(self, id: GoalId) -> Option<MotionMap> {
        self.layout.initial_motion_map_for_docking(id)
    }
}

/// Static Override goal types, including the alliance of low goals.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GoalKind {
    Red,
    Blue,
    Neutral,
    Midfield,
}

impl GoalKind {
    /// Ownership of a colored goal; neutral and midfield goals have no alliance.
    pub const fn alliance(self) -> Option<Alliance> {
        match self {
            Self::Red => Some(Alliance::Red),
            Self::Blue => Some(Alliance::Blue),
            Self::Neutral | Self::Midfield => None,
        }
    }

    /// Nominal top of the housing, measured from the tiles.
    pub const fn height(self) -> Length {
        match self {
            Self::Red | Self::Blue => qty!(82.5 mm),
            Self::Neutral => qty!(146.5 mm),
            Self::Midfield => qty!(222.7 mm),
        }
    }

    const fn riser_height(self) -> Length {
        match self {
            Self::Red | Self::Blue => qty!(0 mm),
            Self::Neutral => qty!(64 mm),
            Self::Midfield => qty!(140.2 mm),
        }
    }
}

/// Stable identity for one of the nine installed Override goals.
///
/// Names use the centered field frame: +X is right and +Y is forward.
/// The identity is independent of alliance ownership (GoalKind).
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum GoalId {
    NorthWest,
    NorthEast,
    WestNorth,
    EastNorth,
    Midfield,
    WestSouth,
    EastSouth,
    SouthWest,
    SouthEast,
}

impl GoalId {
    pub const ALL: [Self; 9] = [
        Self::NorthWest,
        Self::NorthEast,
        Self::WestNorth,
        Self::EastNorth,
        Self::Midfield,
        Self::WestSouth,
        Self::EastSouth,
        Self::SouthWest,
        Self::SouthEast,
    ];
}

/// An installed goal housing in centered field coordinates, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goal {
    pub id: GoalId,
    pub center: DVec2,
    pub kind: GoalKind,
}

impl Goal {
    const fn from_drawing(id: GoalId, x_mm: f64, y_mm: f64, kind: GoalKind) -> Self {
        const CENTER_MM: f64 = 1783.2;
        Self {
            id,
            center: DVec2::new((x_mm - CENTER_MM) * 0.001, (y_mm - CENTER_MM) * 0.001),
            kind,
        }
    }

    /// A yellow/yellow pin is initially seated in each neutral goal in Match.
    /// Approximate the exposed half as a square prism: midpoint of the
    /// 59.6 mm body diameter and 35.6 mm tip, and half of the 165 mm pin.
    /// Appendix A dimensions; seating depth is nominal, not CAD measured.
    fn initial_pin(self) -> Option<Surface> {
        let half = DVec2::splat(qty!(23.8 mm).value);
        Surface::rectangle(self.center - half, self.center + half, qty!(82.5 mm))?
            .with_base_height(self.kind.height())
    }

    /// Full nominal plan-view housing envelope for motion clearance.
    pub fn footprint(self) -> Option<Surface> {
        self.band(qty!(142.5 mm), Length::default(), self.kind.height())
    }

    /// Robot pose when a known body-frame reference point is seated at this goal.
    ///
    /// The reference is expressed from the robot's localization origin, not
    /// the chassis center. This keeps goal docking independent of Footprint's
    /// rectangular collision model.
    pub fn docking_pose(self, heading: Angle, robot_reference: DVec2) -> Option<Pose> {
        if !self.center.is_finite() || !heading.value.is_finite() || !robot_reference.is_finite() {
            return None;
        }
        let heading = wrap_heading(heading);
        Some(Pose::new(
            self.center - rotation(heading).rotate(robot_reference),
            heading,
        ))
    }

    fn band(self, width: Length, bottom: Length, top: Length) -> Option<Surface> {
        let a = 0.5 * width.value;
        let b = a * (core::f64::consts::SQRT_2 - 1.0);
        let vertices = [
            DVec2::new(a, b),
            DVec2::new(b, a),
            DVec2::new(-b, a),
            DVec2::new(-a, b),
            DVec2::new(-a, -b),
            DVec2::new(-b, -a),
            DVec2::new(b, -a),
            DVec2::new(a, -b),
        ];
        Surface::polygon(&vertices.map(|offset| self.center + offset), top - bottom)?
            .with_base_height(bottom)
    }
}

const GOALS: [Goal; 9] = [
    Goal::from_drawing(GoalId::NorthWest, 1185.1, 2979.3, GoalKind::Neutral),
    Goal::from_drawing(GoalId::NorthEast, 2381.3, 2979.3, GoalKind::Blue),
    Goal::from_drawing(GoalId::WestNorth, 587.1, 2381.3, GoalKind::Neutral),
    Goal::from_drawing(GoalId::EastNorth, 2979.3, 2381.3, GoalKind::Blue),
    Goal::from_drawing(GoalId::Midfield, 1783.2, 1783.2, GoalKind::Midfield),
    Goal::from_drawing(GoalId::WestSouth, 587.1, 1185.1, GoalKind::Red),
    Goal::from_drawing(GoalId::EastSouth, 2979.3, 1185.1, GoalKind::Neutral),
    Goal::from_drawing(GoalId::SouthWest, 1185.1, 587.1, GoalKind::Red),
    Goal::from_drawing(GoalId::SouthEast, 2381.3, 587.1, GoalKind::Neutral),
];

impl OverrideLayout {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Match => "override-match",
            Self::Skills => "override-skills",
        }
    }

    /// Both setups install the same nine goal housings according to Appendix A.
    pub const fn goals(self) -> &'static [Goal; 9] {
        match self {
            Self::Match | Self::Skills => &GOALS,
        }
    }

    /// Look up one installed goal without relying on its array position.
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

    /// Nominal initial scoring-object layout for host-side clearance checks.
    /// Appendix A, Scoring Object Locations and Field Element Locations (2026-04-27).
    /// Match and Skills differ in goal contents, not loose-object footprints.
    /// These movable objects must never enter the persistent optical map.
    #[cfg(not(target_os = "vexos"))]
    pub fn initial_motion_map(self) -> Option<MotionMap> {
        let mut map = self.fixed_motion_map()?;
        let a = qty!(598.1 mm).value;
        let b = qty!(1196.1 mm).value;
        let wall = qty!(1783.2 mm).value;
        let prism = |center: DVec2, half: DVec2, height: Length| {
            Surface::rectangle(center - half, center + half, height)
        };
        // Conservative octagonal envelope of the maximum pin/cup diameter.
        let round = |center: DVec2| {
            let half = qty!(40.15 mm).value;
            let tip = half * (core::f64::consts::SQRT_2 - 1.0);
            let vertices = [
                DVec2::new(half, tip),
                DVec2::new(tip, half),
                DVec2::new(-tip, half),
                DVec2::new(-half, tip),
                DVec2::new(-half, -tip),
                DVec2::new(-tip, -half),
                DVec2::new(tip, -half),
                DVec2::new(half, -tip),
            ];
            Surface::polygon(&vertices.map(|offset| center + offset), qty!(165 mm))
        };
        // Four cross-shaped groups of horizontal pins and nested cups.
        for (x, y) in [(-b, b), (-a, a), (a, -a), (b, -b)] {
            let center = DVec2::new(x, y);
            let long = qty!(8 in).value;
            let short = qty!(1.8 in).value;
            map.add(prism(center, DVec2::new(long, short), qty!(165 mm))?);
            map.add(prism(center, DVec2::new(short, long), qty!(165 mm))?);
        }
        // Eight isolated starting objects, including all four Midfield corners.
        for (x, y) in [
            (b, b),
            (a, a),
            (-b, -b),
            (-a, -a),
            (-a, 0.0),
            (a, 0.0),
            (0.0, a),
            (0.0, -a),
        ] {
            map.add(round(DVec2::new(x, y))?);
        }
        // Eight wall stacks of three cups, including their initial pins.
        // Their centers are 40.1 mm from the inner wall; spacing is 80.2 mm.
        let edge = wall - qty!(40.1 mm).value;
        let spacing = qty!(80.2 mm).value;
        for side in [-1.0, 1.0] {
            for along in [-1.0, 1.0] {
                for offset in [-1.0, 0.0, 1.0] {
                    let t = along * a + offset * spacing;
                    map.add(round(DVec2::new(side * edge, t))?);
                    map.add(round(DVec2::new(t, side * edge))?);
                }
            }
        }
        // Toggle bars are mounted atop the perimeter. The wall footprint
        // already bounds their nominal horizontal location; flush registration
        // assumes the stowed robot physically clears the overhead hardware.
        Some(map)
    }

    /// Initial field geometry for a docking approach, excluding only the
    /// selected goal housing. Other goals, loose objects, pins and loaders
    /// remain obstacles. The caller must separately validate the approach
    /// against the selected goal's intended contact geometry.
    #[cfg(not(target_os = "vexos"))]
    pub fn initial_motion_map_for_docking(self, id: GoalId) -> Option<MotionMap> {
        let excluded = self.goal(id).footprint()?;
        let source = self.initial_motion_map()?;
        let mut map = MotionMap::new();
        for &surface in source.surfaces() {
            if surface != excluded {
                map.add(surface);
            }
        }
        Some(map)
    }

    /// Fixed obstacles for a cleared practice field, including goals and loaders.
    #[cfg(not(target_os = "vexos"))]
    pub fn fixed_motion_map(self) -> Option<MotionMap> {
        let mut map = self.motion_map()?;
        let wall = qty!(1783.2 mm).value;
        let depth = qty!(95 mm).value;
        let half = DVec2::new(depth * 0.5, qty!(53.5 mm).value);
        // Loaders sit 290.6 mm from the adjacent perpendicular wall.
        for side in [-1.0, 1.0] {
            for along in [-1.0, 1.0] {
                let center = DVec2::new(
                    side * (wall - half.x),
                    along * (wall - qty!(290.6 mm).value),
                );
                map.add(Surface::rectangle(
                    center - half,
                    center + half,
                    qty!(583.5 mm),
                )?);
            }
        }
        Some(map)
    }

    /// One full-size footprint per goal for host-side route clearance.
    /// Use the chosen field's contact bounds for containment.
    pub fn motion_map(self) -> Option<MotionMap> {
        let mut map = MotionMap::new();
        for &goal in self.goals() {
            map.add(goal.footprint()?);
        }
        Some(map)
    }

    /// Match (FO-2) starts with a pin in every neutral goal, including midfield.
    /// Skills (RSC4) starts with all goals empty.
    pub const fn initial_pin_count(self) -> usize {
        match self {
            Self::Match => 5,
            Self::Skills => 0,
        }
    }

    /// Nominal perimeter and height-filtered goal faces for horizontal range sensors.
    ///
    /// Each tapered section uses the midpoint of its 142.5 mm and 88.8 mm widths.
    /// The octagonal envelope approximates housings with openings and sloped faces.
    /// Include initially placed neutral-goal pins in Match only (SG10 protects
    /// these); omit loose scoring objects and robots. Short neutral risers use
    /// square envelopes to fit the existing 128-face mask without increasing
    /// per-ray overhead. Their 64 mm band is below the Override sensor mounts.
    pub fn surface_map(self, field: Field) -> Option<SurfaceMap> {
        let half = field.contact_bounds()?.half_extents();
        let mut map = field.surface_map()?;
        for &goal in self.goals() {
            if (goal.center.abs() + DVec2::splat(qty!(71.25 mm).value))
                .cmpge(half)
                .any()
            {
                return None;
            }
            let riser = goal.kind.riser_height();
            if riser.value > 0.0 {
                let base = if goal.kind == GoalKind::Neutral {
                    let half = DVec2::splat(qty!(71.25 mm).value);
                    Surface::rectangle(goal.center - half, goal.center + half, riser)?
                } else {
                    goal.band(qty!(142.5 mm), Length::default(), riser)?
                };
                if !map.add(base) {
                    return None;
                }
            }
            if !map.add(goal.band(qty!(115.65 mm), riser, goal.kind.height())?) {
                return None;
            }
            if self == Self::Match
                && matches!(goal.kind, GoalKind::Neutral | GoalKind::Midfield)
                && !map.add(goal.initial_pin()?)
            {
                return None;
            }
        }
        Some(map)
    }
}

#[cfg(test)]
mod docking_tests {
    use super::*;

    #[test]
    fn premade_field_description_exposes_all_nine_named_goals() {
        let field = OverrideField::MATCH_PORTABLE;
        assert_eq!(field.goals().len(), GoalId::ALL.len());
        for id in GoalId::ALL {
            assert_eq!(field.goal(id).id, id);
        }

        let blue = field.goal(GoalId::EastNorth);
        assert_eq!(blue.kind, GoalKind::Blue);
        assert!((blue.center.x - qty!(1196.1 mm).value).abs() < 1e-9);
        assert!((blue.center.y - qty!(598.1 mm).value).abs() < 1e-9);
    }

    #[test]
    fn docking_pose_places_the_robot_reference_at_the_goal_center() {
        let goal = OverrideField::MATCH_PORTABLE.goal(GoalId::EastNorth);
        let reference = DVec2::new(0.0, qty!(8.4 in).value);
        for heading in [qty!(0 deg), qty!(90 deg), qty!(-90 deg), qty!(180 deg)] {
            let pose = goal.docking_pose(heading, reference);
            assert!(pose.is_some(), "invalid docking pose");
            let Some(pose) = pose else { return };
            assert!((pose.transform_point(reference) - goal.center).length() < 1e-9);
        }
    }

    #[test]
    fn docking_map_excludes_only_the_selected_goal() {
        let field = OverrideField::MATCH_PORTABLE;
        let goal = field.goal(GoalId::EastNorth);
        let map = field.initial_motion_map_for_docking(GoalId::EastNorth);
        assert!(map.is_some(), "invalid docking map");
        let Some(map) = map else { return };
        let footprint = goal.footprint();
        assert!(footprint.is_some(), "invalid goal footprint");
        let Some(footprint) = footprint else { return };
        assert!(!map.surfaces().contains(&footprint));
        assert!(map.surfaces().len() > 1);
    }
}
