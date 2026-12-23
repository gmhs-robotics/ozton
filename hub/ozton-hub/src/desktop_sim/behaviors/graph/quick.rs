use super::*;
use crate::desktop_sim::override_game;

#[derive(Clone, Copy)]
pub enum Adjustment {
    Phase(Phase),
    Pin,
    Cup,
    Flip,
    Swap,
    Step(f64),
}
pub fn controls(op: &Op) -> &'static [(&'static str, Adjustment)] {
    use Adjustment::*;
    match op {
        Op::During { .. } => &[
            ("Autonomous", Phase(super::Phase::Autonomous)),
            ("Driver", Phase(super::Phase::Driver)),
        ],
        Op::Stack { .. } => &[("Pin", Pin), ("Cup", Cup), ("Flip", Flip), ("Swap", Swap)],
        Op::Action { .. } | Op::Elapsed { .. } => {
            &[("− 0.1 s", Step(-0.1)), ("+ 0.1 s", Step(0.1))]
        }
        Op::Near { .. } => &[("− 5 cm", Step(-0.05)), ("+ 5 cm", Step(0.05))],
        _ => &[],
    }
}

impl Editor {
    pub fn starter(&mut self) {
        if self.name.is_empty() || !self.nodes().is_empty() {
            return;
        }
        self.view.cancel();
        self.add(
            "Phase",
            Op::During {
                phase: Phase::Driver,
            },
        );
        for cup in [false, true] {
            let mut item = override_game::default_item(self.preview.west);
            if cup {
                override_game::adjust_stack(&mut item, Adjustment::Cup);
            }
            self.add("Stack", Op::Stack { item });
        }
        self.add(
            "Release",
            Op::Action {
                count: 0,
                interval_s: 1.,
                timeout_s: 2.,
                per_entry: false,
            },
        );
        let nodes = &mut self.draft.profiles.get_mut(&self.name).unwrap().nodes;
        nodes[2].inputs = vec![nodes[1].id.clone()];
        nodes[3].inputs = vec![nodes[0].id.clone(), nodes[2].id.clone()];
        self.selected = nodes[1].id.clone();
        self.arrange();
    }
    pub fn quick(&mut self, id: &str, action: Adjustment) {
        let Some(n) = self
            .draft
            .profiles
            .get_mut(&self.name)
            .and_then(|p| p.nodes.iter_mut().find(|n| n.id == id))
        else {
            return;
        };
        self.view.cancel();
        self.selected = id.into();
        self.preview.start = false;
        let step = |x: f64, d: f64| ((x + d) * 100.).round() / 100.;
        match (&mut n.op, action) {
            (Op::During { phase }, Adjustment::Phase(new)) => *phase = new,
            (Op::Action { interval_s, .. }, Adjustment::Step(d)) => {
                *interval_s = step(*interval_s, d).clamp(0.05, 3600.)
            }
            (Op::Near { radius_m, .. }, Adjustment::Step(d)) => {
                *radius_m = step(*radius_m, d).max(0.01)
            }
            (Op::Elapsed { seconds }, Adjustment::Step(d)) => {
                *seconds = step(*seconds, d).clamp(0., 3600.)
            }
            (Op::Stack { item }, a) => override_game::adjust_stack(item, a),
            _ => {}
        }
    }
}
