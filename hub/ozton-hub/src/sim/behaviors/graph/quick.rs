use ozton_sim_core::games::ProjectGame;

use super::*;

#[derive(Clone, Copy)]
pub enum Adjustment {
    Phase(Phase),
    Game(&'static str),
    Step(f64),
}
pub fn controls(game: ProjectGame, op: &Op) -> Vec<(&'static str, Adjustment)> {
    use Adjustment::*;
    match op {
        Op::During { .. } => vec![
            ("Autonomous", Phase(super::Phase::Autonomous)),
            ("Driver", Phase(super::Phase::Driver)),
        ],
        Op::GameItem { .. } => game
            .item_node()
            .into_iter()
            .flat_map(|node| node.adjustments.iter().map(|&id| (id, Game(id))))
            .collect(),
        Op::Action { .. } | Op::Elapsed { .. } => {
            vec![("− 0.1 s", Step(-0.1)), ("+ 0.1 s", Step(0.1))]
        }
        Op::Near { .. } => vec![("− 5 cm", Step(-0.05)), ("+ 5 cm", Step(0.05))],
        _ => vec![],
    }
}

impl Editor {
    pub fn starter(&mut self) {
        if self.name.is_empty() || !self.nodes().is_empty() {
            return;
        }
        let Some(node) = self.game.item_node() else {
            return;
        };
        let items = (node.starter)(self.preview.west);
        if items.is_empty() {
            return;
        }
        self.view.cancel();
        self.add(
            "Phase",
            Op::During {
                phase: Phase::Driver,
            },
        );
        for item in items {
            self.add(node.label, Op::GameItem { item });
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
        let end = nodes.len() - 1;
        for i in 2..end {
            nodes[i].inputs = vec![nodes[i - 1].id.clone()];
        }
        nodes[end].inputs = vec![nodes[0].id.clone(), nodes[end - 1].id.clone()];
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
            (Op::GameItem { item }, Adjustment::Game(id)) => {
                if let Some(node) = self.game.item_node() {
                    (node.adjust)(item, id)
                }
            }
            _ => {}
        }
    }
}
