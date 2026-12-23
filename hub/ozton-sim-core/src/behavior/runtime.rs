use super::{program::Instruction, *};
use crate::{ControllerInput, PhysicsWorld, SimRng};
mod action;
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
    phases: Vec<Phase>,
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
    stress: bool,
    events: Vec<Event>,
    next: f64,
}
struct Tick<'a> {
    world: &'a mut PhysicsWorld,
    elapsed: f64,
    rng: &'a mut SimRng,
    stress: bool,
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
    pub fn new(doc: &Library, route: &str, seed: u64, stress: bool) -> Result<Self, String> {
        doc.validate()?;
        let mut instances = Vec::new();
        for name in doc.assigned(route) {
            let p = &doc.profiles[name];
            instances.push(Instance {
                name: name.clone(),
                phases: p.phases.clone(),
                program: doc.expand(p)?.compile()?,
                states: vec![],
                failed: false,
            });
        }
        let mut runner = Self {
            instances,
            phase: Phase::Disabled,
            start: 0.,
            seed,
            rng: SimRng::new(seed),
            stress,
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
            detail: format!("seed={} stress={}", self.seed, self.stress),
        });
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
            if inst.failed || !inst.phases.contains(&phase) {
                continue;
            }
            let mut tick = Tick {
                world,
                elapsed: time - self.start,
                rng: &mut self.rng,
                stress: self.stress,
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
                        tick.emit(&step.node.id, "failure", reason);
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
