//! Change detection for calls that require attribution by a referee.
use super::{referee::Judge, *};
use crate::field::judging::*;

impl Judge {
    pub(super) fn placements(&mut self, f: &Frame) {
        // Sample stack changes at 50 Hz. They are review evidence only.
        if f.time_s < self.next_check {
            return;
        }
        self.next_check = f.time_s + 0.02;
        let skills = is_skills(f.field.mode);
        // RSC1 permits objects to leave the Skills field.
        if !skills
            && let Some(p) = f.pieces.iter().find(|p| {
                p.active
                    && (0..2).any(|i| {
                        p.pos_m[i].abs()
                            > f.field.half_extents_m[i]
                                + f.field.wall_thickness_m
                                + p.radius_m.hypot(p.half_len_m)
                    })
            })
        {
            self.located(
                f,
                "SG4",
                Decision::Review,
                "Object outside the field. Check removal and return.",
                || Some(Mark::contact(p.pos_m)),
            );
        }
        let goals = Stacks::build(f.field, f.pieces).goal;
        if !self.last_goals.is_empty() {
            for (i, &now) in goals.iter().enumerate() {
                let was = self.last_goals.get(i).copied().flatten();
                if now == was {
                    continue;
                }
                if was.is_some_and(|g| f.field.goals[g].alliance.is_none()) {
                    self.record(
                        f,
                        "SG10",
                        Decision::Review,
                        "An object left a neutral goal. Check attribution and whether it was simply a failed placement (Q&A 3250).",
                    );
                }
                // Skills has no Endgame (Q&A 3242).
                if !skills
                    && f.phase == Phase::Driver
                    && f.remaining_ms.is_some_and(|t| t <= 10_000)
                    && now.is_some_and(|g| f.field.goals[g].quadrant.is_none())
                {
                    self.record(
                        f,
                        "SG12",
                        Decision::Review,
                        "New Midfield placement during Endgame. Check who placed it.",
                    );
                }
            }
        }
        self.last_goals = goals;
    }
}
