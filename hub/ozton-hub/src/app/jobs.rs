//! Snapshot running work from the owners of the underlying tasks. Completion
//! and cancellation never need a second registration or cleanup path.
use super::{App, Source};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum JobId {
    Build(Option<u64>),
    Terminal,
    Sdk,
    Agents,
    CadImport,
    Recordings,
    Behavior(u64),
    CadLoad,
    Replay(u64),
    Save(u64),
}

pub(crate) struct Job {
    pub id: JobId,
    pub label: String,
    pub fraction: Option<f32>,
}

impl Job {
    fn new(id: JobId, label: impl Into<String>, fraction: Option<f32>) -> Self {
        Self {
            id,
            label: label.into(),
            fraction: fraction.filter(|f| f.is_finite()).map(|f| f.clamp(0., 1.)),
        }
    }
}

impl App {
    pub(crate) fn jobs(&self) -> Vec<Job> {
        use JobId::*;
        let mut jobs = Vec::new();
        if self.deployment.busy() {
            jobs.push(Job::new(
                Build(None),
                self.deployment.stage_label(),
                self.deployment.fraction(),
            ));
        }
        for tab in &self.field.tabs {
            if let Source::Simulation(sim) = &tab.source {
                if sim.building_host() {
                    jobs.push(Job::new(
                        Build(Some(tab.id)),
                        format!("{} · {}", sim.build_stage_label(), tab.title()),
                        sim.build_fraction(),
                    ));
                }
                if sim.behaviors.batch_running() {
                    jobs.push(Job::new(
                        Behavior(tab.id),
                        format!("Testing behaviors · {}", tab.title()),
                        None,
                    ));
                }
            }
            if let Some((read, total)) = tab.load_progress() {
                jobs.push(Job::new(
                    Replay(tab.id),
                    format!("Opening {}", tab.title()),
                    (total > 0).then_some(read as f32 / total as f32),
                ));
            }
            let saving = match &tab.source {
                Source::Simulation(sim) => sim.finishing(),
                Source::Usb(live) => live.stopping(),
                Source::Camera(cam) => cam.saving(),
                Source::Shared { .. } | Source::Replay { .. } => false,
            };
            if saving {
                jobs.push(Job::new(
                    Save(tab.id),
                    format!("Saving recording · {}", tab.title()),
                    None,
                ));
            }
        }
        if self.terminal.busy() {
            jobs.push(Job::new(Terminal, "Running terminal command", None));
        }
        if self.updating_sdk {
            jobs.push(Job::new(Sdk, "Updating project SDK", None));
        }
        if self.sim_config.importing() {
            jobs.push(Job::new(CadImport, "Importing Onshape CAD", None));
        }
        if let Some((label, progress)) = self.recordings.progress() {
            jobs.push(Job::new(Recordings, label, progress));
        }
        // Robot and Field can share the same pending CAD asset.
        if self.preview_geometry.initial_robot_load()
            || self
                .field
                .tabs
                .iter()
                .any(|tab| tab.geometry.robot_loading())
        {
            jobs.push(Job::new(CadLoad, "Loading robot CAD", None));
        }
        if let Some(ipc) = &self.ipc {
            let count = ipc.agents.iter().filter(|agent| agent.working()).count();
            if count > 0 {
                let noun = if count == 1 { "agent" } else { "agents" };
                jobs.push(Job::new(Agents, format!("{count} {noun} working"), None));
            }
        }
        jobs
    }
}
