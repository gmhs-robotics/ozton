use std::path::Path;

use ozton_sim_core::{
    ControllerInput, PhysicsWorld,
    behavior::{Library, Runner, Trace},
};

pub(super) struct Session {
    route: String,
    seed: u64,
    stress: bool,
    runner: Runner,
    trace: Option<Trace>,
    partner: Option<ControllerInput>,
}
impl Session {
    pub fn load(root: &Path, route: &str, seed: u64) -> Option<Self> {
        let settings = super::launch::settings();
        let draft = settings.get(Library::LAUNCH_SETTING);
        let doc = match draft {
            Some(json) => serde_json::from_str(json).expect("invalid Hub behavior draft"),
            None => Library::load(root).expect("invalid behaviors.json"),
        };
        if draft.is_none() && doc.assigned(route).is_empty() {
            return None;
        }
        let stress = super::launch::settings().get("OZTON_SIM_BEHAVIOR_STRESS") == Some("1");
        let runner = Runner::new(&doc, route, seed, stress).expect("validated behaviors");
        let trace = super::launch::settings()
            .get(Trace::ENV)
            .map(|path| Trace::create(Path::new(path)).expect("create behavior trace"));
        Some(Self {
            route: route.to_owned(),
            seed,
            stress,
            runner,
            trace,
            partner: None,
        })
    }
    pub fn replace(
        &mut self,
        doc: &Library,
        time_s: f64,
    ) -> Result<(), ozton_sim_core::SimulationError> {
        let next = Runner::new(doc, &self.route, self.seed, self.stress)?;
        self.runner.replace(next, time_s);
        Ok(())
    }
    pub fn owns_partner(&self) -> bool {
        self.partner.is_some()
    }
    pub fn reset(&mut self, time: f64, inputs: &mut [ControllerInput; 2]) {
        if self.partner.take().is_some() {
            inputs[1] = ControllerInput::idle(1)
        }
        self.runner.reset(time);
    }
    pub fn advance(&mut self, world: &mut PhysicsWorld, inputs: &mut [ControllerInput; 2]) {
        let previous = self.owns_partner();
        self.runner.tick(world, &mut self.partner);
        if let Some(input) = self.partner {
            inputs[1] = input
        } else if previous {
            inputs[1] = ControllerInput::idle(1)
        }
        for event in self.runner.drain() {
            if let Some(trace) = &mut self.trace {
                trace.record(&event).expect("record behavior trace")
            }
        }
    }
}
