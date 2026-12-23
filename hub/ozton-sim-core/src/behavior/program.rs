use std::collections::BTreeSet;

use super::*;
pub(super) struct Instruction {
    pub node: Node,
    pub args: Vec<usize>,
}
impl Profile {
    pub(super) fn compile(&self) -> Result<Vec<Instruction>, String> {
        if self.phases.is_empty()
            || self.phases.contains(&Phase::Disabled)
            || self.nodes.is_empty()
            || self.nodes.len() > 256
        {
            return Err("Select enabled phases and add 1–256 nodes".into());
        }
        let mut ids = BTreeSet::new();
        for n in &self.nodes {
            if n.id.trim().is_empty() || !ids.insert(&n.id) {
                return Err(format!("Missing or duplicate ID: {}", n.id));
            }
        }
        let mut indices = BTreeMap::new();
        let mut program = Vec::new();
        while program.len() < self.nodes.len() {
            let before = program.len();
            for n in &self.nodes {
                if indices.contains_key(&n.id) {
                    continue;
                }
                let Some(args) = n
                    .inputs
                    .iter()
                    .map(|id| indices.get(id).copied())
                    .collect::<Option<Vec<usize>>>()
                else {
                    continue;
                };
                if !valid(n, &program, &args, self) {
                    return Err(format!("{}: invalid parameters or input types", n.id));
                }
                indices.insert(&n.id, program.len());
                program.push(Instruction {
                    node: n.clone(),
                    args,
                });
            }
            if before == program.len() {
                return Err("Remove cycles or missing connections".into());
            }
        }
        Ok(program)
    }
}
fn valid(n: &Node, program: &[Instruction], args: &[usize], profile: &Profile) -> bool {
    use Op::*;
    let input = |i: usize| &program[args[i]].node.op;
    let len = args.len();
    let signals = (0..len).all(|i| {
        !matches!(
            input(i),
            Sequence { .. } | Curve { .. } | Partner { .. } | Fail { .. }
        )
    });
    let time = |t: f64| (0.0..=3600.).contains(&t);
    match &n.op {
        Group { .. } => false,
        Action {
            count,
            interval_s,
            timeout_s,
            ..
        } => {
            (2..=3).contains(&len)
                && !matches!(
                    input(0),
                    Sequence { .. } | Curve { .. } | Partner { .. } | Fail { .. }
                )
                && matches!(input(1), Sequence { .. })
                && (len == 2 || matches!(input(2), Curve { .. }))
                && (1..=10000).contains(count)
                && time(*timeout_s)
                && time(*interval_s)
                && *interval_s >= 0.05
        }
        Capture {
            half_m, dwell_s, ..
        } => {
            len == 1
                && matches!(input(0), Action { .. })
                && time(*dwell_s)
                && half_m.iter().all(|&a| a > 0.)
        }
        Contact { .. } => len == 1 && matches!(input(0), Action { .. }),
        Sequence {
            items,
            order,
            weights,
        } => {
            len == 0
                && !items.is_empty()
                && items.len() <= 10000
                && (*order != Order::Weighted
                    || (items.len() == weights.len()
                        && weights.iter().all(|w| *w > 0.)
                        && weights.iter().sum::<f64>().is_finite()))
        }
        Curve { points, spread_mps } => {
            len == 0 && fit(points).is_ok() && (0.0..=1.).contains(spread_mps)
        }
        _ if !signals => false,
        Elapsed { seconds } => len == 0 && time(*seconds),
        Region { zone, .. } => len == 0 && !zone.is_empty(),
        Rect { half_m, .. } => len == 0 && half_m.iter().all(|&v| v > 0.),
        Near { radius_m, .. } => len == 0 && *radius_m > 0.,
        Approaching { .. } => len == 0,
        Heading { tolerance, .. } => len == 0 && (0.0..=180.).contains(tolerance),
        Stationary { mps, deg_s } => len == 0 && *mps >= 0. && *deg_s >= 0.,
        All | Any => len >= 1,
        Not | Edge | Fail { .. } => len == 1,
        Branch => len == 3,
        Count { target } => len == 1 && *target > 0,
        Cooldown { seconds } => len == 1 && time(*seconds) && *seconds > 0.,
        Stable { seconds, jitter_s } => {
            len == 1 && time(*seconds) && *jitter_s >= 0. && *jitter_s <= *seconds
        }
        Assert { timeout_s, .. } => (1..=2).contains(&len) && time(*timeout_s),
        Partner { axes, buttons } => {
            len == 1
                && profile.phases == [Phase::Driver]
                && !axes.contains(&i8::MIN)
                && *buttons < 4096
        }
    }
}
