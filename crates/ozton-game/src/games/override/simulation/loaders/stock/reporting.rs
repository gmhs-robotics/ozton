use super::*;
use crate::simulation::field::judging::Action;
impl Stock {
    pub fn status(&self, f: &Frame) -> Status {
        let stock = self.available(f);
        Status {
            heights_m: f.slide_m.try_into().unwrap_or_default(),
            controls: enabled(f).then(|| Controls {
                lifts: self.lifts,
                pending: std::array::from_fn(|i| {
                    self.jobs[i].as_ref().map_or(0, |j| j.plan.quantity)
                }),
                pins: [Pin::Red, Pin::Blue, Pin::Yellow]
                    .into_iter()
                    .zip(stock)
                    .filter(|(p, _)| supply(f)[*p as usize] > 0)
                    .collect(),
                cups: stock[3],
                west: west(f),
            }),
        }
    }

    pub fn actions(&self, f: &Frame) -> Vec<Action> {
        let mut actions = vec![];
        if enabled(f) {
            for (piece, remaining) in ["red", "blue", "yellow", "cup"]
                .into_iter()
                .zip(self.available(f))
            {
                if remaining == 0 {
                    continue;
                }
                for end in ["north", "south"] {
                    actions.push(Action {
                        id: format!("{end}_{piece}"),
                        label: format!("{end} · {piece}"),
                        remaining,
                    });
                }
            }
        }
        actions
    }
}
