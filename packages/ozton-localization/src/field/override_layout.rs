//! Nominal fixed goal housings from the 2026–2027 Override manual, Appendix A.

use ozton_math::{geometry::DVec2, qty, uom::si::f64::Length};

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

/// An installed goal housing in centered field coordinates, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goal {
    pub center: DVec2,
    pub kind: GoalKind,
}

impl Goal {
    const fn from_drawing(x_mm: f64, y_mm: f64, kind: GoalKind) -> Self {
        const CENTER_MM: f64 = 1783.2;
        Self {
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
    Goal::from_drawing(1185.1, 2979.3, GoalKind::Neutral),
    Goal::from_drawing(2381.3, 2979.3, GoalKind::Blue),
    Goal::from_drawing(587.1, 2381.3, GoalKind::Neutral),
    Goal::from_drawing(2979.3, 2381.3, GoalKind::Blue),
    Goal::from_drawing(1783.2, 1783.2, GoalKind::Midfield),
    Goal::from_drawing(587.1, 1185.1, GoalKind::Red),
    Goal::from_drawing(2979.3, 1185.1, GoalKind::Neutral),
    Goal::from_drawing(1185.1, 587.1, GoalKind::Red),
    Goal::from_drawing(2381.3, 587.1, GoalKind::Neutral),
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
mod tests {
    use super::*;

    #[test]
    fn override_layouts_keep_static_goals_and_mount_height_visibility() {
        use ozton_math::{geometry::Pose, path::clearance::Footprint};

        for layout in [OVERRIDE, OVERRIDE_SKILLS] {
            let motion = layout.motion_map().unwrap();
            assert_eq!(motion.surfaces().len(), 9);
            let fixed = layout.fixed_motion_map().unwrap();
            assert_eq!(fixed.surfaces().len(), 13);
            let initial = layout.initial_motion_map().unwrap();
            assert!(
                fixed
                    .surfaces()
                    .iter()
                    .all(|surface| initial.surfaces().contains(surface))
            );
            let chassis = Footprint::new(qty!(38 cm), qty!(38 cm)).unwrap();
            for field in [Field::PORTABLE, Field::METAL] {
                let map = layout.surface_map(field).unwrap();
                let half = field.contact_bounds().unwrap().half_extents();
                let clearance = motion.clearance(chassis, half, qty!(0 mm)).unwrap();
                for goal in layout.goals() {
                    assert!(!clearance.contains_pose(Pose::new(goal.center, Default::default())));
                }
                assert!(clearance.contains_pose(Pose::new(DVec2::splat(0.3), Default::default())));
                assert_eq!(map.faces().count(), 100 + 4 * layout.initial_pin_count());
                assert_eq!(layout.goals()[4].center, DVec2::ZERO);
                let match_pins = usize::from(layout == OverrideLayout::Match);
                for (height, count) in [
                    (50., 60),
                    (92., 44),
                    (206., 12 + 16 * match_pins),
                    (240., 4 + 4 * match_pins),
                ] {
                    assert_eq!(
                        map.faces()
                            .filter(|face| face.visible_at(qty!((height) mm)))
                            .count(),
                        count
                    );
                }
            }
        }
        assert_ne!(OVERRIDE.name(), OVERRIDE_SKILLS.name());
        assert_eq!(OVERRIDE.initial_pin_count(), 5);
        assert_eq!(OVERRIDE.initial_motion_map().unwrap().surfaces().len(), 53);
        assert_eq!(
            OVERRIDE_SKILLS
                .initial_motion_map()
                .unwrap()
                .surfaces()
                .len(),
            53
        );
        assert_eq!(OVERRIDE_SKILLS.initial_pin_count(), 0);
        let too_small = Field::rectangle(qty!(1 m), qty!(1 m), qty!(30 cm)).unwrap();
        assert!(OVERRIDE.surface_map(too_small).is_none());
    }
}

#[cfg(test)]
mod pin_tests {
    use ozton_math::{geometry::Pose, localization::range::cast_masked};

    use super::*;

    #[test]
    fn elevated_sensor_sees_match_pin_but_not_empty_skills_goal() {
        let goal = GOALS[0];
        let pose = Pose::new(goal.center - DVec2::Y * 0.30, Default::default());
        for (layout, expected) in [(OVERRIDE, true), (OVERRIDE_SKILLS, false)] {
            let map = layout.surface_map(Field::PORTABLE).unwrap();
            let faces: Vec<_> = map.faces().collect();
            let mask = faces.iter().enumerate().fold(0u128, |mask, (index, face)| {
                if face.visible_at(qty!(8.125 in)) {
                    mask | (1u128 << index)
                } else {
                    mask
                }
            });
            let hit = cast_masked(pose, Pose::default(), &faces, mask).unwrap();
            assert_eq!((hit.distance - (0.30 - 0.0238)).abs() < 1e-9, expected);
        }
    }
}
