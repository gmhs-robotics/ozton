//! Traits shared by a competition game's firmware and simulator integrations.

#[cfg(feature = "override")]
#[path = "override/mod.rs"]
pub mod override_game;

use crate::{Alliance, Field};

/// A game chooses its own layout, observations and score. A snapshot can
/// borrow the world's data without copying pieces or allocating a new frame.
///
/// A target drill can count hits and disqualify a false start.
///
/// ~~~
/// use ozton_field::{Game, Referee};
///
/// struct Drill;
/// struct Judge { false_start: bool }
///
/// impl Game for Drill {
///     type Mode = usize;
///     type Layout = Vec<bool>;
///     type Snapshot<'a> = &'a [bool];
///     type Score = usize;
///     type Frame<'a> = bool;
///     type Referee = Judge;
///
///     fn setup(&self, targets: usize) -> Vec<bool> { vec![false; targets] }
///     fn score(&self, hits: &[bool]) -> usize { hits.iter().filter(|&&hit| hit).count() }
///     fn new_referee(&self) -> Judge { Judge { false_start: false } }
/// }
///
/// impl Referee<bool, usize> for Judge {
///     fn observe(&mut self, moved_early: &bool) { self.false_start |= *moved_early; }
///     fn adjudicate(&self, _: &bool, score: &mut usize) {
///         if self.false_start { *score = 0; }
///     }
/// }
///
/// let mut targets = Drill.setup(3);
/// targets[1] = true;
/// let mut judge = Drill.new_referee();
/// judge.observe(&true);
/// judge.observe(&false);
/// let mut score = Drill.score(&targets);
/// judge.adjudicate(&false, &mut score);
/// assert_eq!(score, 0);
/// let mut next_score = Drill.score(&targets);
/// Drill.new_referee().adjudicate(&false, &mut next_score);
/// assert_eq!(next_score, 1);
/// ~~~
pub trait Game {
    type Mode;
    type Layout;
    type Snapshot<'a>;
    type Score;
    type Frame<'a>;
    type Referee: for<'a> Referee<Self::Frame<'a>, Self::Score>;

    fn setup(&self, mode: Self::Mode) -> Self::Layout;
    fn score(&self, snapshot: Self::Snapshot<'_>) -> Self::Score;
    /// Create independent match history for each run or reset.
    fn new_referee(&self) -> Self::Referee;
}

/// Observe every tick, including phase changes. Adjudication can be
/// repeated for display or recording without advancing match history.
pub trait Referee<Frame, Score> {
    fn observe(&mut self, frame: &Frame);
    fn adjudicate(&self, frame: &Frame, score: &mut Score);
}

/// A configured competition layout, with the rules for that game.
pub trait GameField: Field {
    type Rules: GameRules;

    fn rules(&self) -> Self::Rules;
}

/// Rules that can be evaluated without simulator contacts or robot hardware.
pub trait GameRules {
    fn robot_limits(&self) -> RobotLimits;
    fn phase_durations(&self, format: MatchFormat) -> PhaseDurations;
    fn autonomous_side(&self, alliance: Alliance, point_m: [f64; 2]) -> f64;
    fn overlaps_shared_area(&self, point_m: [f64; 2], radius_m: f64) -> bool;
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MatchFormat {
    HeadToHead,
    AutonomousSkills,
    DriverSkills,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PhaseDurations {
    pub autonomous_s: u32,
    pub driver_s: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotLimits {
    pub starting_span_m: f64,
    pub horizontal_span_m: f64,
    pub height_m: f64,
}
