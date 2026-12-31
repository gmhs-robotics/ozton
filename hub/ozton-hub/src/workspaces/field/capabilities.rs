use ozton_workspace::field::{Capabilities, World};

use super::{Source, Workspace};
use crate::{app::commands::Action, shell::commands::Command};

#[derive(Clone, Copy)]
pub(crate) struct Provider {
    pub label: &'static str,
    pub icon: &'static str,
    pub command: fn() -> Command,
    pub claims: Capabilities,
}

const PHYSICAL: Capabilities = Capabilities {
    world: World::Shared("physical"),
    robot: true,
    recordable: true,
};
const PRIVATE: Capabilities = Capabilities {
    world: World::Private,
    robot: true,
    recordable: true,
};
pub(crate) const USB: Provider = Provider {
    label: "USB",
    icon: "usb",
    command: || Command::AddUsb,
    claims: PHYSICAL,
};
pub(crate) const PHONE: Provider = Provider {
    label: "iPhone",
    icon: "camera",
    command: || Command::AddPhone,
    claims: Capabilities {
        robot: false,
        ..PHYSICAL
    },
};
pub(crate) const SIMULATION: Provider = Provider {
    label: "Simulation",
    icon: "sim",
    command: || Command::SetupSimulation,
    claims: PRIVATE,
};
pub(crate) const RECORDING: Provider = Provider {
    label: "Recording",
    icon: "record",
    command: || Command::Action(Action::OpenRecording),
    claims: Capabilities {
        robot: false,
        recordable: false,
        ..PRIVATE
    },
};
pub(crate) const PROVIDERS: &[Provider] = &[SIMULATION, USB, PHONE, RECORDING];

impl Source {
    pub(super) fn locks_layout(&self) -> bool {
        matches!(self,Self::Simulation(sim) if sim.locked())
    }
    pub(super) fn set_layout(&mut self, layout: crate::scene::FieldLayout) {
        if let Self::Simulation(sim) = self {
            sim.set_field_layout(layout);
        }
    }

    pub(crate) fn provider(&self) -> Option<Provider> {
        match self {
            Self::Shared { .. } => None,
            Self::Usb(_) => Some(USB),
            Self::Camera(_) => Some(PHONE),
            Self::Simulation(_) => Some(SIMULATION),
            Self::Replay { .. } => Some(RECORDING),
        }
    }
    pub(crate) fn remote_control(&self) -> bool {
        self.has_field_control() && matches!(self, Self::Simulation(_))
    }
    pub(crate) fn has_field_control(&self) -> bool {
        match self {
            Self::Usb(live) => live.field_status().is_some_and(|status| status.controller),
            Self::Simulation(sim) => sim.running(),
            _ => false,
        }
    }
}

impl Workspace {
    pub(crate) fn admission(&self, provider: Provider) -> Result<(), &'static str> {
        let Some(session) = self.active.and_then(|view| self.session_id(view)) else {
            return Ok(());
        };
        if self.busy_session(session) {
            return Err("Stop recording before adding a source");
        }
        provider.claims.admit(
            self.tabs
                .iter()
                .filter(|tab| self.session_id(tab.id) == Some(session))
                .filter_map(|tab| tab.source.provider().map(|provider| provider.claims)),
        )
    }
}
