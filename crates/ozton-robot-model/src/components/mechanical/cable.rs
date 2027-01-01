//! Continuous massless lines over point guides, fixed wraps and round CAD supports.
use serde::{Deserialize, Serialize};

use crate::{SimRobotSpec, engineering::monofilament_80lb as cable};

mod contact_path;
mod geometry;
mod installed;
mod path {
    //! Retain only cable bindings for live preview and rendering.

    use rapier3d_f64::prelude::Pose;

    use super::{Cable, route::Route};
    use crate::{ModelError, SimRobotSpec};

    pub struct CablePath {
        pub(super) route: Route<usize>,
        pub(super) bodies: Vec<(String, Pose)>,
    }

    impl CablePath {
        pub fn new(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
            let mut path = Self::bind(cable, robot)?;
            let pose = |i: usize| path.bodies[i].1;
            path.route
                .follow(pose)
                .ok_or("Cannot resolve spacer contacts.")?;
            // Older centered ties only stored the connector. Recover the initial
            // point on the rim once, then keep that material point on the body.
            let centered = |s: &super::geometry::Site<usize>| s.radius > 0. && s.tie.is_none();
            if centered(&path.route.start) || centered(&path.route.end) {
                let mut first = None;
                let mut last = None;
                path.route
                    .visit(
                        pose,
                        |_, a, _, b| {
                            first.get_or_insert(a);
                            last = Some(b);
                        },
                        |_| {},
                    )
                    .ok_or("Cannot locate string ends.")?;
                for (s, point) in [(&mut path.route.start, first), (&mut path.route.end, last)] {
                    if centered(s) {
                        let local =
                            pose(s.body).inverse_transform_point(point.ok_or("Missing span")?);
                        s.tie = Some(super::Tie {
                            radial: (local - s.center).normalize().into(),
                            winding: None,
                            wrap_rad: 0.,
                        });
                    }
                }
            }
            Ok(path)
        }

        pub(super) fn bind(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
            let poses = robot.starting_poses()?;
            let mut bodies = Vec::<(String, Pose)>::new();
            let route = cable.route(robot, |body| {
                if let Some(index) = bodies.iter().position(|(id, _)| id == body) {
                    return index;
                }
                let b = robot.bodies.iter().find(|b| b.id == body).unwrap();
                bodies.push((
                    b.id.clone(),
                    poses.get(body).copied().unwrap_or_else(|| {
                        ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
                    }),
                ));
                bodies.len() - 1
            })?;
            Ok(Self { route, bodies })
        }

        /// Arc contact at each tie, including partial turns, in string order.
        pub fn turns(&self) -> [f64; 2] {
            [self.route.start, self.route.end]
                .map(|s| s.tie.map_or(0., |t| t.wrap_rad / std::f64::consts::TAU))
        }

        pub fn length_m(&self) -> Result<f64, ModelError> {
            self.route
                .visit(|i| self.bodies[i].1, |_, _, _, _| {}, |_| {})
                .ok_or_else(|| "No clear tangent. Check spacer spacing and alignment.".into())
        }

        pub fn segments(
            &self,
            transform: impl Fn(&str) -> Option<([f64; 3], [f64; 4])>,
            segment: impl FnMut([f64; 3], [f64; 3]),
        ) -> Option<f64> {
            let pose = |i: usize| {
                let (id, rest) = &self.bodies[i];
                transform(id).map_or(*rest, |(p, q)| ozton_rigid_body::pose(p, q))
            };
            self.route.segments(pose, segment)
        }
    }
}
mod pose {
    //! Carry the contact path through a starting-pose edit. A final quaternion
    //! alone cannot distinguish zero travel from several complete rotations.
    use std::f64::consts::FRAC_PI_2;

    use super::{Cable, CablePath, InstalledCable, Pulley, route::Route};
    use crate::{ModelError, SimRobotSpec, components::ComponentProfiles};

    impl<P> Route<P> {
        pub(super) fn save_contacts(&self, cable: &mut Cable) {
            cable.start_tie = self.start.tie;
            cable.end_tie = self.end.tie;
            if !cable.spacers.is_empty() {
                cable.pulleys = self
                    .guides
                    .iter()
                    .filter_map(|guide| {
                        let (i, winding) = guide.contact?;
                        Some(Pulley {
                            entry: cable.spacers[i].clone(),
                            winding: Some(winding),
                            ..Default::default()
                        })
                    })
                    .collect();
            }
        }
    }

    impl InstalledCable {
        /// Retain contacts from the most recent tension solve.
        pub fn save_contacts(&self, cable: &mut Cable) {
            self.route.save_contacts(cable);
        }
    }

    impl SimRobotSpec {
        /// Move tied points with their surfaces without resizing the cut string.
        pub fn follow_strings(&self, target: &mut ComponentProfiles) -> Result<(), ModelError> {
            if target.cables.is_empty() {
                return Ok(());
            }
            let mut paths = target
                .cables
                .iter()
                .map(|(id, c)| Ok((id.clone(), CablePath::new(c, self)?)))
                .collect::<Result<Vec<_>, ModelError>>()?;
            let mut pose = target.clone();
            let mut steps = 1usize;
            let mut rotations = Vec::new();
            for j in &self.joints {
                let at = |p: &ComponentProfiles| {
                    p.start_joints_rad.get(&j.id).copied().unwrap_or_default()
                };
                let from = at(&self.components);
                let delta = at(target) - from;
                if delta != 0. {
                    // Keep each rotation below the half-turn ambiguity in atan2.
                    steps = steps.max((delta.abs() / FRAC_PI_2).ceil() as usize);
                    rotations.push((&j.id, from, delta));
                }
            }
            // Bound work for an untrusted numeric entry in the editor.
            if steps > u16::MAX as usize {
                return Err("Rotation is too large to trace in one pose edit.".into());
            }
            for step in 1..=steps {
                let t = step as f64 / steps as f64;
                for &(id, from, delta) in &rotations {
                    pose.start_joints_rad.insert(id.clone(), from + t * delta);
                }
                let poses = self.poses_for(if step == steps { target } else { &pose })?;
                for (id, path) in &mut paths {
                    path.route
                        .follow(|i| {
                            let (body, rest) = &path.bodies[i];
                            poses.get(body).copied().unwrap_or(*rest)
                        })
                        .ok_or_else(|| format!("Cannot trace {id} through this pose."))?;
                }
            }
            for (id, path) in paths {
                path.route
                    .save_contacts(target.cables.get_mut(&id).expect("bound cable"));
            }
            Ok(())
        }
    }
}
mod segments {
    //! Finite-diameter display geometry for the resolved contacts.
    use std::{cell::RefCell, f64::consts::TAU};

    use rapier3d_f64::prelude::{Pose, Rotation, Vector};

    use super::{
        geometry::{Arc, End},
        route::Route,
    };

    enum Piece {
        Span(Vector, Vector),
        Wrap { arc: Arc, steps: usize },
    }

    impl Route<usize> {
        pub(super) fn segments(
            &self,
            pose: impl Fn(usize) -> Pose,
            mut segment: impl FnMut([f64; 3], [f64; 3]),
        ) -> Option<f64> {
            let pieces = RefCell::new(Vec::new());
            let length = self.visit(
                pose,
                |_, a, _, b| pieces.borrow_mut().push(Piece::Span(a, b)),
                |arc| {
                    // Limit chord sagitta relative to the rope diameter so
                    // thin strings remain on the outside of wide supports.
                    let radius = arc.radial.length();
                    let step = (4. * (self.diameter / (16. * radius)).min(1.).sqrt().asin())
                        .min(10_f64.to_radians());
                    let steps = (arc.angle / step).ceil() as usize;
                    pieces.borrow_mut().push(Piece::Wrap { arc, steps });
                },
            )?;
            let mut pieces = pieces.into_inner();
            // Authored turns are serialized as floats. Reject geometry beyond the
            // tessellation budget before emitting a partial string or allocating a mesh.
            const MAX_SEGMENTS_PER_STRING: usize = u16::MAX as usize;
            pieces
                .iter()
                .try_fold(MAX_SEGMENTS_PER_STRING, |remaining, piece| {
                    remaining.checked_sub(match piece {
                        Piece::Span(..) => 1,
                        Piece::Wrap { steps, .. } => *steps,
                    })
                })?;
            // Leave one rope diameter of clearance between consecutive turns at
            // equal angles. The free span meets the helix at its shifted tangent.
            let advance = |arc: &Arc| arc.axis * (2. * self.diameter * (arc.angle / TAU));
            for i in 0..pieces.len() {
                match &pieces[i] {
                    Piece::Wrap { arc, .. } => match arc.terminal {
                        Some(End::Start) => {
                            let offset = advance(arc);
                            if let Some(Piece::Span(a, _)) = pieces.get_mut(i + 1) {
                                *a += offset;
                            }
                        }
                        Some(End::Finish) => {
                            let offset = advance(arc);
                            if let Some(Piece::Span(_, b)) =
                                i.checked_sub(1).and_then(|j| pieces.get_mut(j))
                            {
                                *b += offset;
                            }
                        }
                        None => {}
                    },
                    Piece::Span(..) => {}
                }
            }
            for piece in pieces {
                match piece {
                    Piece::Span(a, b) => segment(a.into(), b.into()),
                    Piece::Wrap { arc, steps } => {
                        let travel = match arc.terminal {
                            Some(End::Start) => advance(&arc),
                            Some(End::Finish) => -advance(&arc),
                            None => Vector::ZERO,
                        };
                        let start = match arc.terminal {
                            Some(End::Finish) => arc.center - travel,
                            _ => arc.center,
                        };
                        let mut prev = start + arc.radial;
                        for i in 1..=steps {
                            let t = i as f64 / steps as f64;
                            let next = start
                                + travel * t
                                + Rotation::from_axis_angle(arc.axis, arc.angle * t) * arc.radial;
                            segment(prev.into(), next.into());
                            prev = next;
                        }
                    }
                }
            }
            Some(length)
        }
    }
}
mod terminal;
pub use path::CablePath;
mod pull;
pub use pull::Pull;
pub mod route;
mod slide {
    //! A lift rail between two stops on a support, with a pin on the carriage.
    //! The pin's projection along the rail sets travel. Preserve its lateral offset.
    use std::collections::BTreeMap;

    use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};
    use serde::{Deserialize, Serialize};

    use super::route::{connector, position};
    use crate::SimRobotSpec;

    #[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    pub struct LinearSlide {
        pub lower: String,
        pub upper: String,
        pub carriage: String,
    }

    impl LinearSlide {
        pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
            let lower = connector(robot, &self.lower)?;
            let upper = connector(robot, &self.upper)?;
            let pin = connector(robot, &self.carriage)?;
            if lower.body_id != upper.body_id || pin.body_id == lower.body_id {
                return Err(
                    "choose two stops on one support and a separate moving carriage".into(),
                );
            }
            let rail = position(robot, upper) - position(robot, lower);
            // Allow roundoff at a stop after transforming between CAD frames.
            const TOLERANCE_M: f64 = 1e-9;
            let length = rail.length();
            if !length.is_finite() || length <= TOLERANCE_M {
                return Err("choose two distinct rail stops".into());
            }
            let travel = (position(robot, pin) - position(robot, lower)).dot(rail / length);
            if !(-TOLERANCE_M..=length + TOLERANCE_M).contains(&travel) {
                return Err("place the carriage between the rail stops".into());
            }
            Ok(())
        }

        pub fn install(
            &self,
            robot: &SimRobotSpec,
            links: &BTreeMap<String, RigidBodyHandle>,
            sim: &mut RapierWorld,
        ) -> ImpulseJointHandle {
            let find = |id: &str| connector(robot, id).expect("validated slide");
            let (lower, upper, pin) = (find(&self.lower), find(&self.upper), find(&self.carriage));
            let (parent, child) = (links[&lower.body_id], links[&pin.body_id]);
            let (p, c) = (sim.bodies[parent].position(), sim.bodies[child].position());
            let start = Vector::from(lower.position_body_m);
            let rail = Vector::from(upper.position_body_m) - start;
            let axis = rail.normalize();
            let rotation = Rotation::from_rotation_arc(Vector::X, axis);
            let local = Vector::from(pin.position_body_m);
            let pin_in_parent = p.inverse_transform_point(c.transform_point(local));
            let travel = (pin_in_parent - start).dot(axis).clamp(0.0, rail.length());
            let joint = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
                .local_frame1(Pose::from_parts(pin_in_parent, rotation))
                .local_frame2(Pose::from_parts(
                    local,
                    c.rotation.inverse() * p.rotation * rotation,
                ))
                .limits(JointAxis::LinX, [-travel, rail.length() - travel])
                .contacts_enabled(true);
            sim.insert_impulse_joint(parent, child, joint)
        }
    }

    impl LinearSlide {
        pub(crate) fn validate_all(
            profiles: &std::collections::BTreeMap<String, Self>,
            robot: &crate::SimRobotSpec,
        ) -> Result<(), crate::ModelError> {
            for (id, slide) in profiles {
                slide
                    .validate(robot)
                    .map_err(|e| format!("slide {id}: {e}"))?;
            }
            Ok(())
        }
    }
}
mod support;

pub use installed::InstalledCable;
pub use slide::LinearSlide;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Rope {
    #[default]
    Monofilament80lb,
    Custom {
        diameter_m: f64,
        young_modulus_pa: f64,
        breaking_force_n: f64,
    },
}

impl Rope {
    /// Diameter, effective tensile modulus, rated breaking force, in SI.
    /// The preset's modulus is an estimate. See the simulator component guide.
    pub fn properties(self) -> (f64, f64, f64) {
        match self {
            Self::Monofilament80lb => (
                cable::DIAMETER_IN * crate::spec::INCH_M,
                cable::MODULUS_PA,
                cable::BREAKING_LOAD_LBF * 4.448_221_615_260_5,
            ),
            Self::Custom {
                diameter_m,
                young_modulus_pa,
                breaking_force_n,
            } => (diameter_m, young_modulus_pa, breaking_force_n),
        }
    }

    fn axial_rigidity(self) -> f64 {
        let (diameter, modulus, _) = self.properties();
        modulus * std::f64::consts::FRAC_PI_4 * diameter.powi(2)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cable {
    /// Drawn routes infer round ends and use the configured starting pose.
    #[serde(default)]
    pub selected_only: bool,
    /// Selected round supports that can intercept a free span.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub spacers: Vec<String>,
    /// Use a round profile at this end. A centered mate takes its tie from the initial span.
    #[serde(default)]
    pub surface_start: bool,
    #[serde(default)]
    pub surface_end: bool,
    /// Body-local rim attachment and the side chosen while pulling the line.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_tie: Option<Tie>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_tie: Option<Tie>,
    pub start: String,
    #[serde(default)]
    pub pulleys: Vec<Pulley>,
    pub end: String,
    /// Total unstretched length including all turns on both ends.
    pub length_m: f64,
    #[serde(default)]
    pub rope: Rope,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pulley {
    /// Rotation around the imported cylinder axis, in route order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub winding: Option<Winding>,
    /// Use just the entry for an ideal point guide. For a fixed wrap, specify
    /// both tangent points on the same support and the arc length between them.
    pub entry: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit: Option<String>,
    #[serde(default)]
    pub wrap_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release: Option<Release>,
}

/// Empirical retention envelope for this pulley and routing. None means captive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Release {
    pub slack_m: f64,
    pub duration_s: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CableState {
    /// Last resolved path and slack. Check `unresolved` before using these as measurements.
    pub path_m: f64,
    pub slack_m: f64,
    pub tension_n: f64,
    pub broken: bool,
    /// The solver could not resolve this sample. Retry on the next physics step.
    #[serde(default)]
    pub unresolved: bool,
    /// One-based positions in the original pulley list, in order of release.
    pub derailed: Vec<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Winding {
    Positive,
    Negative,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tie {
    pub radial: [f64; 3],
    /// Continuous arc at the tie, including full turns. Zero is a direct span.
    #[serde(default)]
    pub wrap_rad: f64,
    pub winding: Option<Winding>,
}

impl Cable {
    /// Taut path at the configured initial pose, including all contact arcs.
    pub fn initial_path_m(&self, robot: &SimRobotSpec) -> Result<f64, crate::ModelError> {
        CablePath::new(self, robot)?.length_m()
    }

    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let (diameter, modulus, strength) = self.rope.properties();
        if [
            diameter,
            modulus,
            strength,
            self.length_m,
            self.rope.axial_rigidity() / self.length_m,
        ]
        .iter()
        .any(|&x| !x.is_finite() || x <= 0.0)
        {
            return Err(
                "length, diameter, modulus and breaking force must be positive and finite".into(),
            );
        }
        if self
            .spacers
            .iter()
            .enumerate()
            .any(|(i, id)| id == &self.start || id == &self.end || self.spacers[..i].contains(id))
        {
            return Err("Choose distinct endpoints and spacers.".into());
        }
        self.initial_path_m(robot)?;
        Ok(())
    }
}

impl Cable {
    pub(crate) fn validate_all(
        profiles: &std::collections::BTreeMap<String, Self>,
        robot: &crate::SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        for (id, cable) in profiles {
            cable
                .validate(robot)
                .map_err(|e| format!("cable {id}: {e}"))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tie_tests;
#[cfg(test)]
mod winding_tests;

#[cfg(test)]
mod tests {
    use rapier3d_f64::prelude::{Pose, Vector};

    use super::{Winding, geometry::Site, route::Route};

    fn site(x: f64, y: f64, z: f64, radius: f64) -> Site<usize> {
        Site {
            body: 0,
            center: Vector::new(x, y, z),
            axis: Vector::Z,
            radius,
            tie: None,
        }
    }

    fn line() -> Route<usize> {
        Route {
            diameter: 0.001,
            start: site(-5., 0., 0., 0.5),
            end: site(5., 0., 0., 0.5),
            spacers: vec![site(0., 0., 0., 1.)],
            guides: vec![],
            angles: Vec::new(),
        }
    }

    fn update(r: &mut Route<usize>) -> f64 {
        r.follow(|_| Pose::IDENTITY).unwrap();
        r.visit(|_| Pose::IDENTITY, |_, _, _, _| {}, |_| {})
            .unwrap()
    }

    #[test]
    fn lifting_clear_then_returning_restores_the_same_tangent() {
        for sign in [-1., 1.] {
            let mut r = line();
            r.spacers[0].body = 1;
            let update = |r: &mut Route<usize>, y: f64| {
                let pose = |i: usize| Pose::from_translation(Vector::Y * (i as f64) * sign * y);
                r.follow(pose).unwrap();
                r.visit(pose, |_, _, _, _| {}, |_| {}).unwrap()
            };
            update(&mut r, 0.5);
            let turn = r.guides[0].contact;
            let expected = 2. * (24_f64.sqrt() - 0.5 + 0.2_f64.asin());
            let measured = update(&mut r, 0.);
            assert!(
                (measured - expected).abs() < 1e-10,
                "{measured} vs {expected} {:?}",
                r.guides[0].angle
            );
            for y in [0.5, 0.9, 1., 1.1, 1.5] {
                update(&mut r, y);
            }
            assert!(r.guides.is_empty());
            assert_eq!(update(&mut r, 1.5), 9.);
            for y in [1.1, 1., 0.9, 0.5, 0.] {
                update(&mut r, y);
            }
            assert_eq!(r.guides[0].contact, turn);
            assert!((update(&mut r, 0.) - expected).abs() < 1e-10);
        }
    }

    #[test]
    fn first_hit_is_independent_of_pick_order_and_preserves_depth() {
        let mut r = line();
        r.spacers = vec![site(2., -0.75, 0.4, 1.), site(-2., 0.25, -0.3, 1.)];
        update(&mut r);
        assert_eq!(r.guides.len(), 2);
        assert_eq!(r.guides[0].contact, Some((1, Winding::Positive)));
        assert_eq!(r.guides[1].contact, Some((0, Winding::Negative)));
        let mut heights = vec![];
        r.visit(
            |_| Pose::IDENTITY,
            |_, x, _, y| heights.push((x.z, y.z)),
            |_| {},
        )
        .unwrap();
        assert_eq!(heights, vec![(0., -0.3), (-0.3, 0.4), (0.4, 0.)]);
    }

    #[test]
    fn passing_well_above_or_below_keeps_the_chosen_side() {
        for sign in [-1., 1.] {
            let mut r = line();
            for i in (-20..=50).rev() {
                r.end.center.y = sign * f64::from(i) * 0.1;
                update(&mut r);
            }
            let mut side = 0.;
            r.visit(
                |_| Pose::IDENTITY,
                |_, _, _, _| {},
                |arc| side = arc.radial.y,
            )
            .unwrap();
            assert!(sign * side > 0.9);
        }
    }

    #[test]
    fn skew_spacers_preserve_both_local_contact_planes() {
        let mut r = line();
        r.spacers = vec![site(-2., 0.25, -0.3, 1.), site(2., -0.75, 0.4, 1.)];
        r.spacers[1].axis = Vector::new(0., 0.4, 1.).normalize();
        update(&mut r);
        assert_eq!(r.guides.len(), 2);
        let mut arcs = 0;
        r.visit(
            |_| Pose::IDENTITY,
            |_, _, _, _| {},
            |arc| {
                assert!(arc.axis.dot(arc.radial).abs() < 1e-9);
                assert!((arc.radial.length() - 1.).abs() < 1e-9);
                arcs += 1;
            },
        )
        .unwrap();
        assert_eq!(arcs, 2);
    }
}
