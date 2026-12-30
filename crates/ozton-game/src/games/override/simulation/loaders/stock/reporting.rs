use super::*;
use crate::simulation::field::judging::Action;
impl Stock {
    pub fn status(&self, f: &Frame) -> Status {
        let stock = self.available(f);
        Status {
            heights_m: f.slide_m.try_into().unwrap_or_default(),
            controls: enabled(f).then(|| Controls {
                lifts: self.lifts,
                revisions: self.revisions,
                pending_back: std::array::from_fn(|i| {
                    self.jobs[i]
                        .as_ref()
                        .is_some_and(|j| j.plan.entry == Entry::Back)
                }),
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
        if let Some(controls) = self.status(f).controls {
            for (piece, remaining) in ["red", "blue", "yellow", "cup"]
                .into_iter()
                .zip(self.available(f))
            {
                if remaining == 0 {
                    continue;
                }
                for end in ["north", "south"] {
                    let Ok(plan) = DropPlan::parse(&format!("{end}_{piece}"))
                        .and_then(|p| controls.evaluate(p))
                    else {
                        continue;
                    };
                    actions.push(Action {
                        id: serde_json::json!({
                            "loader": plan.loader, "pin": plan.pin, "cup": plan.cup,
                            "expected": plan.expected,
                        })
                        .to_string(),
                        label: format!("{end} · {piece}"),
                        remaining,
                    });
                }
            }
        }
        actions
    }
}
