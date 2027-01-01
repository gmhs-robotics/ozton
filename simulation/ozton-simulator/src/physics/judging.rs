mod behavior;
mod fixtures {
    //! A field mechanism has a finite travel and a force-limited actuator. Body
    //! displacement is measured after solving, including stalls against a robot.
    use rapier3d_f64::prelude::{
        ImpulseJointHandle, JointAxis, PrismaticJointBuilder, RigidBodyBuilder, RigidBodyHandle,
    };

    use super::*;

    pub(super) struct Slide {
        body: RigidBodyHandle,
        joint: ImpulseJointHandle,
        target: f64,
        spec: SlideSpec,
    }

    impl PhysicsWorld {
        pub(super) fn install_slides(&mut self, specs: Vec<SlideSpec>) {
            let sim = &mut self.engine.sim;
            for spec in specs {
                let ground = sim.insert_body(RigidBodyBuilder::fixed());
                // The actuator supports the weight of the carriage.
                let body = sim.insert_body(
                    RigidBodyBuilder::dynamic()
                        .gravity_scale(0.)
                        .soft_ccd_prediction(self.engine.ccd_prediction),
                );
                let guide = spec.guide.and_then(|index| {
                    sim.colliders.iter().find_map(|(h, c)| {
                        (tag(c) == world::OBSTACLE + index as u128).then_some((h, *c.position()))
                    })
                });
                if let Some((handle, at)) = guide {
                    sim.colliders
                        .set_parent(handle, Some(ground), &mut sim.bodies);
                    sim.colliders[handle].set_position_wrt_parent(at);
                }
                let handles: Vec<_> = sim
                    .colliders
                    .iter()
                    .filter_map(|(h, c)| {
                        let i = u32::try_from(tag(c).checked_sub(world::OBSTACLE)?).ok()?;
                        spec.parts
                            .contains(&(i as usize))
                            .then_some((h, *c.position()))
                    })
                    .collect();
                // Apply force through the carriage mass center. A joint at field
                // origin gives the solver a long lever arm on a light mechanism.
                let center = handles.iter().map(|(_, at)| at.translation).sum::<Vector>()
                    / handles.len().max(1) as f64;
                for (h, at) in handles {
                    sim.colliders.set_parent(h, Some(body), &mut sim.bodies);
                    let c = &mut sim.colliders[h];
                    c.set_position_wrt_parent(at);
                    c.set_position(at);
                    c.set_mass(spec.mass_kg / spec.parts.len() as f64);
                }
                let w = spec.response_rad_s;
                let joint = sim.insert_impulse_joint(
                    ground,
                    body,
                    PrismaticJointBuilder::new(Vector::Z)
                        .local_anchor1(center)
                        .local_anchor2(center)
                        .limits([0., spec.travel_m])
                        .contacts_enabled(false)
                        .motor_position(0., w * w, 2. * w)
                        .motor_max_force(spec.max_force_n),
                );
                self.judging.slides.push(Slide {
                    body,
                    joint,
                    target: 0.,
                    spec,
                });
                self.judging.slide_m.push(0.);
            }
        }

        pub(super) fn read_slides(&mut self) {
            for (i, s) in self.judging.slides.iter().enumerate() {
                self.judging.slide_m[i] = self.engine.sim.bodies[s.body].translation().z;
            }
        }

        /// Stream moving field geometry more frequently than settled scores.
        pub fn field_in_motion(&self) -> bool {
            self.judging
                .slides
                .iter()
                .any(|s| self.engine.sim.bodies[s.body].linvel().z.abs() > 0.005)
                || self
                    .toggles
                    .iter()
                    .any(|t| t.angular_speed_radps.abs() > 0.05)
        }

        pub(super) fn drive_slides(&mut self, judge: &dyn Referee) {
            for (i, s) in self.judging.slides.iter_mut().enumerate() {
                let target = judge.slide_target(i).clamp(0., s.spec.travel_m);
                if target != s.target {
                    s.target = target;
                    let w = s.spec.response_rad_s;
                    self.engine
                        .sim
                        .impulse_joints
                        .get_mut(s.joint, true)
                        .expect("installed slide")
                        .data
                        .set_motor_position(JointAxis::LinX, target, w * w, 2. * w);
                }
            }
        }
    }
}
mod geometry {
    use rapier3d_f64::prelude::{Aabb, Collider, ColliderHandle};

    use super::*;

    pub(super) struct ScoringCollider {
        pub handle: ColliderHandle,
        // Exact cylinder and hull bounds require multiple support queries.
        // These padded bounds only reject work, so near-boundary cases use the exact shape.
        local_bounds: Aabb,
    }

    impl PhysicsWorld {
        pub(super) fn scoring_colliders(&self) -> Vec<ScoringCollider> {
            let sim = &self.engine.sim;
            self.robot_physics
                .links
                .values()
                .flat_map(|&body| sim.bodies[body].colliders())
                .map(|&handle| ScoringCollider {
                    handle,
                    local_bounds: sim.colliders[handle]
                        .shape()
                        .compute_local_aabb()
                        .loosened(super::super::CONTACT_TOLERANCE_M),
                })
                .collect()
        }
    }

    impl ScoringCollider {
        pub(super) fn extend_envelope(
            &self,
            collider: &Collider,
            level: &Pose,
            lo: &mut Vector,
            hi: &mut Vector,
        ) {
            let pose = *level * *collider.position();
            let outer = self.local_bounds.transform_by(&pose);
            if lo.cmple(outer.mins).all() && hi.cmpge(outer.maxs).all() {
                return;
            }
            let exact = collider.shape().compute_aabb(&pose);
            *lo = lo.min(exact.mins);
            *hi = hi.max(exact.maxs);
        }

        pub(super) fn observe_zones(
            &self,
            collider: &Collider,
            zones: &[(Arc<str>, SharedShape, Aabb)],
            robot: &mut RobotScorePose,
        ) {
            if robot.projections.len() == zones.len() {
                return;
            }
            let outer = self.local_bounds.transform_by(collider.position());
            let mut exact = None;
            for (name, prism, area) in zones {
                if !overlaps_xy(area, &outer) || robot.in_zone(name) {
                    continue;
                }
                let exact = exact.get_or_insert_with(|| collider.compute_aabb());
                if !overlaps_xy(area, exact) {
                    continue;
                }
                let at = Pose::from_translation(Vector::Z * exact.center().z);
                if let Ok(Some(contact)) = query::contact(
                    &at,
                    prism.as_ref(),
                    collider.position(),
                    collider.shape(),
                    0.,
                ) && contact.dist < -1e-9
                {
                    robot.projections.push(Projection {
                        id: name.clone(),
                        point_m: contact.point2.to_array(),
                        pose: *collider.position(),
                        shape: collider.shared_shape().clone(),
                    });
                }
            }
        }
    }

    fn overlaps_xy(a: &Aabb, b: &Aabb) -> bool {
        a.maxs.x > b.mins.x && a.mins.x < b.maxs.x && a.maxs.y > b.mins.y && a.mins.y < b.maxs.y
    }
}
mod measurement;
use std::sync::Arc;

use rapier3d_f64::{
    geometry::BoundingVolume,
    math::{Pose, Rotation, Vector},
    parry::query,
    prelude::SharedShape,
};

use super::{PhysicsWorld, RobotScorePose, ScoreRecord, contact_materials::tag, world};
use crate::{
    competition::{CompetitionMode, Snapshot},
    field::judging::*,
};

#[derive(Default)]
pub(super) struct Judging {
    slides: Vec<fixtures::Slide>,
    slide_m: Vec<f64>,
    referee: Option<Box<dyn Referee>>,
    projection_height: f64,
    zones: Vec<(Arc<str>, SharedShape, rapier3d_f64::prelude::Aabb)>,
    colliders: Vec<geometry::ScoringCollider>,
    robot: RobotScorePose,
    previous_links: Vec<Pose>,
    last_motion_s: f64,
    competition: Option<Snapshot>,
}

impl PhysicsWorld {
    pub(super) fn reset_judging(&mut self) {
        self.judging = Judging::default();

        // A prism taller than the largest link, recentered on each collider,
        // gives an unbounded vertical projection without clipping raised arms.
        let h = self
            .robot_physics
            .links
            .values()
            .flat_map(|&b| self.engine.sim.bodies[b].colliders())
            .map(|&c| {
                self.engine.sim.colliders[c]
                    .shape()
                    .compute_local_bounding_sphere()
                    .radius
            })
            .fold(0.0, f64::max)
            .max(1.);
        self.judging.projection_height = h;
        for zone in &self.field_spec.zones {
            let points: Vec<_> = zone
                .polygon_xy_m
                .iter()
                .flat_map(|&[x, y]| [-h, h].map(|z| Vector::new(x, y, z)))
                .collect();
            if let Some(s) = SharedShape::convex_hull(&points) {
                self.judging.zones.push((
                    Arc::from(zone.id.as_str()),
                    s.clone(),
                    s.compute_local_aabb(),
                ));
            }
        }
        self.refresh_judging_robot();
        let Some(referee) = self.field_impl.referee() else {
            return;
        };
        self.install_slides(referee.slides(&self.field_spec));
        self.judging.referee = Some(referee);
    }

    pub(super) fn refresh_judging_robot(&mut self) {
        self.judging.colliders = self.scoring_colliders();
        self.judging.previous_links.clear();
        self.measure_robot();
    }

    fn frame(&self) -> Frame<'_> {
        Frame {
            field: &self.field_spec,
            pieces: &self.pieces,
            toggles: &self.toggles,
            robot: &self.judging.robot,
            time_s: self.sim_time_s,
            phase: self.behavior_phase(),
            remaining_ms: self
                .competition()
                .clock
                .and_then(|clock| clock.remaining_ms),
            slide_m: &self.judging.slide_m,
        }
    }
    pub fn competition(&self) -> Snapshot {
        self.judging.competition.unwrap_or_default()
    }

    /// Standalone physics can run without a field switch. An attached switch
    /// can inhibit actuation independently of the caller's stop request.
    pub(super) fn field_disabled(&self) -> bool {
        self.judging
            .competition
            .is_some_and(|state| !state.enabled())
    }

    pub fn set_competition(&mut self, state: Snapshot) {
        let old = self.competition();
        self.judging.competition = Some(state);
        if old.mode() != state.mode() {
            self.observe_game();
        }
    }

    pub(super) fn observe_game(&mut self) {
        let Some(mut judge) = self.judging.referee.take() else {
            return;
        };
        self.measure_robot();
        self.read_slides();
        judge.observe_frame(&self.frame());
        self.drive_slides(judge.as_ref());
        if let Some(release) = judge.pending(&self.frame()) {
            let _ = self.release(judge.as_mut(), release);
        }
        self.judging.referee = Some(judge);
    }

    pub fn evaluate_score(&self) -> Option<ScoreRecord> {
        if let Some(judge) = &self.judging.referee {
            return Some(judge.score_frame(&self.frame()));
        }
        let mut robot = RobotScorePose::default();
        self.measure_into(&mut robot);
        self.field_impl.evaluate_score(
            &self.field_spec,
            &self.pieces,
            &self.toggles,
            std::slice::from_ref(&robot),
            self.competition().mode() == CompetitionMode::Autonomous,
        )
    }
}

impl PhysicsWorld {
    pub fn game_action(&mut self, id: &str) -> Result<(), crate::SimulationError> {
        let mut judge = self
            .judging
            .referee
            .take()
            .ok_or("No referee for this field")?;
        let result = judge
            .action(id, &self.frame())
            .map_err(crate::SimulationError::from)
            .and_then(|request| match request {
                Some(release) => self.release(judge.as_mut(), release),
                None => Ok(()),
            });
        self.judging.referee = Some(judge);
        result
    }

    fn release(
        &mut self,
        judge: &mut dyn Referee,
        release: Release,
    ) -> Result<(), crate::SimulationError> {
        let result = self.insert_release(&release);
        judge.released(
            &release,
            self.sim_time_s,
            result
                .as_ref()
                .map(|_| ())
                .map_err(|e| e as &dyn std::error::Error),
        );
        result
    }

    fn insert_release(&mut self, release: &Release) -> Result<(), crate::SimulationError> {
        let default = Default::default();
        let material = self
            .field_impl
            .components()
            .map(|c| &c.pieces)
            .unwrap_or(&default);
        // Preflight every object before committing any part of the group.
        for piece in &release.pieces {
            let shape = piece.collider(material).build();
            let at = world::pose(piece.pos_m, piece.quat_xyzw) * *shape.position();
            let bounds = shape.shape().compute_aabb(&at);
            for (_, c) in self
                .engine
                .sim
                .colliders
                .iter()
                .filter(|(_, c)| c.is_enabled() && !c.is_sensor())
            {
                if bounds.intersects(&c.compute_aabb())
                    && !query::intersection_test(&at, shape.shape(), c.position(), c.shape())
                        .is_ok_and(|hit| !hit.intersecting)
                {
                    return Err("Release obstructed".into());
                }
            }
        }
        for piece in &release.pieces {
            let i = self.pieces.len();
            self.engine.insert_piece(piece, material);
            self.engine.sim.bodies[self.engine.pieces[i]]
                .set_linvel(release.velocity_mps.into(), true);
            let mut state = piece.state(i);
            state.vel_mps = release.velocity_mps;
            self.pieces.push(state);
        }
        Ok(())
    }
}
