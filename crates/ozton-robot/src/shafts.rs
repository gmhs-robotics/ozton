//! Kinematic shaft graph shared by CAD import, simulation and firmware.
use std::collections::VecDeque;

/// A plain gear mesh inverts rotation. Reversed mates and chains preserve it.
pub fn signed_ratio(speed: f64, same_direction: bool) -> Option<f64> {
    (speed.is_finite() && speed.abs() > 1e-9).then_some(if same_direction { speed } else { -speed })
}

/// A signed ratio and efficiency for each directed edge between joint indices.
pub struct ShaftGraph(Vec<Vec<(usize, f64, f64)>>);
#[derive(Clone, Copy)]
pub struct Member {
    pub index: usize,
    pub ratio: f64,
    pub efficiency: f64,
}
impl ShaftGraph {
    pub fn new(count: usize) -> Self {
        Self(vec![vec![]; count])
    }
    pub fn connect(&mut self, a: usize, b: usize, ratio: f64, efficiency: f64) {
        self.0[a].push((b, ratio, efficiency));
        self.0[b].push((a, ratio.recip(), efficiency));
    }
    fn visit(&self, seed: usize, ratios: &mut [Option<f64>]) -> Option<Vec<Member>> {
        let mut queue = VecDeque::from([Member {
            index: seed,
            ratio: 1.,
            efficiency: 1.,
        }]);
        let mut members = Vec::new();
        ratios[seed] = Some(1.);
        while let Some(cur) = queue.pop_front() {
            members.push(cur);
            for &(index, edge, eff) in &self.0[cur.index] {
                let ratio = cur.ratio * edge;
                if !ratio.is_finite() || ratio == 0. {
                    return None;
                }
                if let Some(old) = ratios[index] {
                    if (old - ratio).abs() > 1e-8 * old.abs().max(ratio.abs()) {
                        return None;
                    }
                } else {
                    ratios[index] = Some(ratio);
                    queue.push_back(Member {
                        index,
                        ratio,
                        efficiency: cur.efficiency * eff,
                    });
                }
            }
        }
        Some(members)
    }
    /// Returns None if a cycle implies two different speeds for one shaft.
    pub fn groups(&self) -> Option<Vec<Vec<Member>>> {
        let mut ratios = vec![None; self.0.len()];
        let mut groups = vec![];
        for seed in 0..self.0.len() {
            if ratios[seed].is_none() {
                groups.push(self.visit(seed, &mut ratios)?);
            }
        }
        Some(groups)
    }
    pub fn relative_to(&self, seed: usize) -> Option<Vec<Member>> {
        self.0.get(seed)?;
        self.visit(seed, &mut vec![None; self.0.len()])
    }
}
#[test]
fn signed_ratios_must_agree_around_a_loop() {
    let mut graph = ShaftGraph::new(4);
    graph.connect(0, 1, -2., 0.9);
    graph.connect(1, 2, -3., 1.);
    graph.connect(2, 0, 1. / 6., 1.);
    assert_eq!(graph.groups().unwrap().len(), 2);
    assert_eq!(graph.relative_to(1).unwrap()[1].ratio, -0.5);
    graph.connect(0, 2, -6., 1.);
    assert!(graph.groups().is_none());
    assert!(graph.relative_to(2).is_none());
}
