use super::{program::Instruction, *};
use crate::{ControllerInput, PhysicsWorld, SimRng};
mod evaluate;

#[derive(Default)]
struct State {
    high: bool,
    previous: bool,
    consumed_entry: bool,
    start: Option<f64>,
    next: f64,
    count: u32,
    order: Vec<usize>,
    pieces: std::ops::Range<usize>,
    blocked: Option<String>,
    velocity: Option<[f64; 3]>,
    pending: bool,
}
struct Instance {
    name: String,
    program: Vec<Instruction>,
    states: Vec<State>,
    failed: bool,
}
pub struct Runner {
    instances: Vec<Instance>,
    phase: Phase,
    start: f64,
    seed: u64,
    rng: SimRng,
    events: Vec<Event>,
    next: f64,
}
struct Tick<'a> {
    world: &'a mut PhysicsWorld,
    elapsed: f64,
    rng: &'a mut SimRng,
    profile: &'a str,
    events: &'a mut Vec<Event>,
    partner: &'a mut Option<ControllerInput>,
}
impl Tick<'_> {
    fn emit(&mut self, id: &str, kind: &str, detail: impl Into<String>) {
        self.events.push(Event {
            time_s: self.world.sim_time_s,
            profile: self.profile.to_owned(),
            node: id.into(),
            kind: kind.into(),
            detail: detail.into(),
        })
    }
}
impl Runner {
    pub fn new(doc: &Library, route: &str, seed: u64) -> Result<Self, crate::SimulationError> {
        let instances = doc
            .compile_route(route)?
            .into_iter()
            .map(|(name, program)| Instance {
                name: name.to_owned(),
                program,
                states: vec![],
                failed: false,
            })
            .collect();
        let mut runner = Self {
            instances,
            phase: Phase::Disabled,
            start: 0.,
            seed,
            rng: SimRng::new(seed),
            events: vec![],
            next: 0.,
        };
        runner.reset(0.);
        Ok(runner)
    }
    pub fn reset(&mut self, time_s: f64) {
        for inst in &mut self.instances {
            inst.states.clear()
        }
        self.next = time_s;
        self.phase = Phase::Disabled;
        self.rng = SimRng::new(self.seed);
        self.events.push(Event {
            time_s,
            profile: String::new(),
            node: String::new(),
            kind: "reset".into(),
            detail: format!("seed={}", self.seed),
        });
    }

    /// Apply a validated project draft while preserving the phase clock and
    /// state of profiles whose compiled behavior is unchanged.
    pub fn replace(&mut self, mut next: Self, time_s: f64) {
        let mut previous = std::mem::take(&mut self.instances);
        for incoming in &mut next.instances {
            let unchanged = previous.iter().position(|old| {
                old.name == incoming.name
                    && old.program.len() == incoming.program.len()
                    && old.program.iter().zip(&incoming.program).all(|(a, b)| {
                        a.node.id == b.node.id && a.node.op == b.node.op && a.args == b.args
                    })
            });
            if let Some(index) = unchanged {
                *incoming = previous.swap_remove(index);
            } else {
                incoming.states = incoming.program.iter().map(|_| State::default()).collect();
            }
        }
        for old in previous {
            for (step, state) in old.program.iter().zip(old.states) {
                if state.high {
                    self.events.push(Event {
                        time_s,
                        profile: old.name.clone(),
                        node: step.node.id.clone(),
                        kind: "off".into(),
                        detail: "Profile changed".into(),
                    });
                }
            }
        }
        self.instances = next.instances;
        self.next = time_s;
    }
    pub fn drain(&mut self) -> impl Iterator<Item = Event> + '_ {
        self.events.drain(..)
    }
    pub fn tick(&mut self, world: &mut PhysicsWorld, partner: &mut Option<ControllerInput>) {
        let time = world.sim_time_s;
        let phase = world.behavior_phase();
        if self.phase != phase {
            self.start = time;
            self.next = time;
            self.phase = phase;
            *partner = None;
            for inst in &mut self.instances {
                for (step, state) in inst.program.iter().zip(&inst.states) {
                    let mut emit = |kind: &str, detail: &str| {
                        self.events.push(Event {
                            time_s: time,
                            profile: inst.name.clone(),
                            node: step.node.id.clone(),
                            kind: kind.into(),
                            detail: detail.into(),
                        })
                    };
                    if state.high {
                        emit("off", "")
                    }
                    if state.pending && !inst.failed {
                        emit("failure", "Phase ended before assertion passed")
                    }
                }
                inst.failed = false;
                inst.states = inst.program.iter().map(|_| State::default()).collect();
            }
        }
        if phase == Phase::Disabled || time + 1e-9 < self.next {
            return;
        }
        // Sample at 100 Hz in simulated time, independently of display and IPC cadence.
        self.next = time + 0.01;
        *partner = None;
        for inst in &mut self.instances {
            if inst.failed {
                continue;
            }
            let mut tick = Tick {
                world,
                elapsed: time - self.start,
                rng: &mut self.rng,
                profile: &inst.name,
                events: &mut self.events,
                partner,
            };
            for (i, step) in inst.program.iter().enumerate() {
                let (prior, rest) = inst.states.split_at_mut(i);
                let s = &mut rest[0];
                match tick.evaluate(step, s, prior, &inst.program) {
                    Ok(high) => {
                        if high != s.high {
                            tick.emit(&step.node.id, if high { "on" } else { "off" }, "")
                        }
                        s.high = high;
                    }
                    Err(reason) => {
                        tick.emit(&step.node.id, "failure", reason.to_string());
                        inst.failed = true;
                        if inst
                            .program
                            .iter()
                            .any(|n| matches!(n.node.op, Op::Partner { .. }))
                        {
                            *tick.partner = None
                        }
                        break;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
#[test]
fn live_reordering_preserves_profile_state_and_changes_evaluation_order() {
    let mut library = Library::default();
    for name in ["First", "Second"] {
        library.profiles.insert(
            name.into(),
            Profile {
                nodes: vec![Node {
                    id: "timer".into(),
                    inputs: vec![],
                    xy: [0.; 2],
                    op: Op::Elapsed { seconds: 1. },
                }],
            },
        );
    }
    library
        .routes
        .insert("route".into(), vec!["First".into(), "Second".into()]);
    let mut runner = Runner::new(&library, "route", 42).unwrap();
    runner.instances[0].states.push(State {
        count: 3,
        ..Default::default()
    });
    library.routes.get_mut("route").unwrap().reverse();
    runner.replace(Runner::new(&library, "route", 42).unwrap(), 0.1);
    assert_eq!(runner.instances[0].name, "Second");
    assert_eq!(runner.instances[1].name, "First");
    assert_eq!(runner.instances[1].states[0].count, 3);
}

impl Tick<'_> {
    fn action(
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
        match self.world.behavior_action(item, s.velocity) {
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
