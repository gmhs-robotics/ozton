mod behavior;
mod fixtures;
mod measurement;
mod release;
use std::sync::Arc;

use rapier3d_f64::{
    geometry::BoundingVolume,
    math::{Pose, Rotation, Vector},
    parry::query,
    prelude::SharedShape,
};

use super::{PhysicsWorld, RobotScorePose, ScoreRecord, contact_materials::tag, world};
use crate::{
    field::judging::*,
    protocol::{COMP_AUTONOMOUS, COMP_DISABLED},
};

#[derive(Default)]
pub(super) struct Judging {
    slides: Vec<fixtures::Slide>,
    slide_m: Vec<f64>,
    referee: Option<Box<dyn Referee>>,
    projection_height: f64,
    zones: Vec<(Arc<str>, SharedShape, rapier3d_f64::prelude::Aabb)>,
    robot: RobotScorePose,
    previous_links: Vec<Pose>,
    last_motion_s: f64,
    phase: Phase,
    remaining_ms: Option<u64>,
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
        let Some(referee) = self.field_impl.referee() else {
            return;
        };
        self.install_slides(referee.slides(&self.field_spec));
        self.measure_robot();
        self.judging.referee = Some(referee);
    }

    fn frame(&self) -> Frame<'_> {
        Frame {
            field: &self.field_spec,
            pieces: &self.pieces,
            toggles: &self.toggles,
            robot: &self.judging.robot,
            time_s: self.sim_time_s,
            phase: self.judging.phase,
            remaining_ms: self.judging.remaining_ms,
            slide_m: &self.judging.slide_m,
        }
    }
    pub fn set_competition(&mut self, flags: u32, remaining_ms: Option<u64>) {
        self.judging.remaining_ms = remaining_ms;
        let phase = if flags & COMP_DISABLED != 0 {
            Phase::Disabled
        } else if flags & COMP_AUTONOMOUS != 0 {
            Phase::Autonomous
        } else {
            Phase::Driver
        };
        if self.judging.phase != phase {
            self.judging.phase = phase;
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

    pub fn evaluate_score(&self, auton_phase: bool) -> Option<ScoreRecord> {
        if let Some(judge) = &self.judging.referee {
            return Some(judge.score_frame(&self.frame(), auton_phase));
        }
        let mut robot = RobotScorePose::default();
        self.measure_into(&mut robot);
        self.field_impl.evaluate_score(
            &self.field_spec,
            &self.pieces,
            &self.toggles,
            std::slice::from_ref(&robot),
            auton_phase,
        )
    }
}

#[test]
fn start_check_distinguishes_a_settled_drivetrain_from_a_rolling_one() {
    use crate::SimRobotSpec;
    let path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let spec = SimRobotSpec::discover(&path).unwrap();
    for rolling in [false, true] {
        let mut world =
            PhysicsWorld::new(spec.clone(), "override_match", (1.2, 0., 0.), 42).unwrap();
        world.set_competition(COMP_DISABLED, None);
        world.step(0.3, true);
        if rolling {
            for &handle in world.robot_physics.links.values() {
                world.engine.sim.bodies[handle].set_linvel(Vector::X * 0.1, true);
            }
        }
        world.step(0.001, true);
        world.set_competition(COMP_AUTONOMOUS, None);
        let score = world.evaluate_score(true).unwrap();
        assert_eq!(
            score.referee.findings.iter().any(|f| f.rule == "SG1e"),
            rolling
        );
    }
}
