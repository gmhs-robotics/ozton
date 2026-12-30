//! Read-only cursor over a decoded recording. Sampling is independent of wall time,
//! playback state, rendering and transport. Missing tracks remain absent.
use std::collections::BTreeMap;

use ozton_analysis::{log::Session, mechanism_playback};
use ozton_log::JointPosition;
use ozton_simulator::protocol::BodyPose;

use crate::{field::Piece, poses, simulation};

#[derive(Clone, Copy)]
pub struct Frame<'a> {
    session: &'a Session,
    pub seconds: f64,
}
impl<'a> Frame<'a> {
    pub fn at(session: &'a Session, seconds: f64) -> Self {
        Self { session, seconds }
    }
    pub fn session(self) -> &'a Session {
        self.session
    }
    pub fn estimate(self) -> Option<poses::Pose> {
        poses::estimate_at(self.session, self.seconds)
    }
    pub fn truth(self) -> Option<simulation::SessionTruth> {
        simulation::sim_truth_at(self.session, self.seconds)
    }
    pub fn pieces(self) -> Option<Vec<Piece>> {
        simulation::sim_pieces_at(self.session, self.seconds)
    }
    pub fn joints(self) -> impl Iterator<Item = JointPosition<'a>> {
        mechanism_playback::at(self.session, self.seconds)
    }
    pub fn bodies(self) -> Option<BTreeMap<String, BodyPose>> {
        simulation::sim_bodies_at(self.session, self.seconds)
    }
    /// Hold the chassis at the body snapshot timestamp when rendering robot-relative motion.
    pub fn robot_relative(self) -> Option<(simulation::TruthPose3D, BTreeMap<String, BodyPose>)> {
        let at = self
            .session
            .latest(simulation::BODY_POSES, self.seconds)?
            .time?;
        let sampled = Self::at(self.session, at);
        Some((sampled.truth()?.pose, sampled.bodies()?))
    }
}

#[cfg(test)]
mod tests;
