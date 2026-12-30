use super::*;

impl Stock {
    pub fn observe(&mut self, f: &Frame) {
        let manual_enabled = enabled(f);
        let station = manual_enabled.then(|| west(f));
        if self.manual_west.is_some() && self.manual_west != station {
            self.revisions = self.revisions.map(|r| r + 1);
            if self.jobs.iter().any(Option::is_some) {
                self.jobs = [None, None];
                self.last = Some("Loading closed · cancelled remaining drops".into());
            }
        }
        self.manual_west = station;
        if manual_enabled || f.phase == Phase::Disabled {
            self.scripted_lifts = [false; 2];
        }
        if !manual_enabled && !self.scripted_lifts.contains(&true) {
            // Stop the operator at the measured height when the period ends.
            if self.active {
                self.active = false;
                for (target, height) in self.targets.iter_mut().zip(f.slide_m) {
                    *target = *height;
                }
            }
            self.hold_until = [0.; 2];
            return;
        }
        self.active = true;
        for end in 0..2 {
            if !manual_enabled && !self.scripted_lifts[end] {
                continue;
            }
            let i = index(f, end);
            let back = self.jobs[end]
                .as_ref()
                .is_some_and(|j| j.plan.entry == Entry::Back);
            // Keep the chute open through a hand-off and avoid cycling at a zone edge.
            if back || f.robot.in_zone(LoaderId::ALL[i].zone_id()) {
                self.hold_until[end] = f.time_s + HOLD_S;
            }
            let up = match self.lifts[end] {
                Lift::Auto => f.time_s < self.hold_until[end],
                Lift::Up => true,
                Lift::Down => false,
            };
            self.targets[i] = if up { STROKE } else { 0. };
        }
    }

    pub fn target(&self, i: usize) -> f64 {
        self.targets[i]
    }
}
