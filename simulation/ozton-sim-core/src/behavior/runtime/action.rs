use super::*;
impl Tick<'_> {
    pub(super) fn action(
        &mut self,
        step: &Instruction,
        s: &mut State,
        program: &[Instruction],
        high: bool,
    ) -> Result<bool, crate::SimulationError> {
        let Op::Action {
            count,
            interval_s,
            timeout_s,
            per_entry,
        } = step.node.op
        else {
            unreachable!()
        };
        let Op::Sequence {
            items,
            order,
            weights,
        } = &program[step.args[1]].node.op
        else {
            unreachable!()
        };
        let count = if count == 0 {
            items.len() as u32
        } else {
            count
        };
        let id = &step.node.id;
        let now = self.elapsed;
        if !high {
            s.consumed_entry = false;
            s.start = None;
            s.blocked = None;
            return Ok(false);
        }
        if s.count >= count || now + 1e-9 < s.next || (per_entry && s.consumed_entry) {
            return Ok(false);
        }
        let i = s.count as usize % items.len();
        if s.start.is_none() {
            s.start = Some(now);
            if i == 0 {
                s.order = (0..items.len()).collect();
                if *order == Order::Shuffle {
                    for j in (1..items.len()).rev() {
                        let k = (self.rng.next_f64() * (j + 1) as f64) as usize;
                        s.order.swap(j, k);
                    }
                }
            }
            if *order == Order::Weighted {
                let mut sample = self.rng.next_f64() * weights.iter().sum::<f64>();
                s.order[i] = weights
                    .iter()
                    .position(|w| {
                        sample -= w;
                        sample < 0.
                    })
                    .unwrap_or(weights.len() - 1);
            }
            if let Some(&curve) = step.args.get(2) {
                let Op::Curve { points, spread_mps } = &program[curve].node.op else {
                    unreachable!()
                };
                s.velocity =
                    Some(fit(points)?.map(|v| v + self.rng.uniform(-spread_mps, *spread_mps)));
            }
        }
        let item = &items[s.order[i]];
        match self.world.behavior_action(item, s.velocity, self.stress) {
            Ok(pieces) => {
                s.consumed_entry = true;
                s.pieces = pieces;
                s.count += 1;
                s.next = now + interval_s;
                s.start = None;
                s.blocked = None;
                self.emit(
                    id,
                    "release",
                    format!("#{} {item} velocity={:?}", s.count, s.velocity),
                );
                Ok(true)
            }
            Err(reason) => {
                let reason = reason.to_string();
                if s.blocked.as_ref() != Some(&reason) {
                    self.emit(id, "blocked", &reason);
                    s.blocked = Some(reason.clone());
                }
                if now - s.start.unwrap() + 1e-9 >= timeout_s {
                    return Err(format!("Release #{}: {reason}", s.count + 1).into());
                }
                s.next = now + 0.05;
                Ok(false)
            }
        }
    }
}
