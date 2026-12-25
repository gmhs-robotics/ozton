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

pub fn autonomous_win_point(halves: u32, goals: u32, has_robot: bool, touches_wall: bool) -> bool {
    halves >= scoring::AWP_HALVES as u32
        && goals >= scoring::AWP_GOALS as u32
        && has_robot
        && !touches_wall
}
