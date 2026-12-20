//! Independent field sessions and the common view of their data.
mod camera;
#[cfg(unix)]
mod ipc;
mod poll;
mod render;
mod tab;
#[cfg(test)]
mod tests;
mod ui;

use std::sync::Arc;

pub(crate) use poll::capture_name;
pub(crate) use tab::{Data, Source, Tab};

use crate::{
    companion::{self, SessionStatus},
    desktop_geometry::Geometry,
    desktop_replay::Replay,
    desktop_sim::Sim,
    desktop_tasks::Loaded,
};

#[derive(Default)]
pub(crate) struct Workspace {
    pub tabs: Vec<Tab>,
    pub active: Option<u64>,
    pub last_replay: Option<u64>,
    next_id: u64,
    reveal_tab: Option<u64>,
    tiled: bool,
    hide_sidebar: bool,
    hide_timeline: bool,
    listener: Option<companion::Listener>,
    listen_address: String,
    listener_error: String,
    publishers: std::collections::BTreeMap<String, companion::Camera>,
    pub pending_recordings: std::collections::VecDeque<std::path::PathBuf>,
}

impl Workspace {
    pub fn add(&mut self, source: Source) -> u64 {
        self.next_id += 1;
        let id = self.next_id;
        let follow_live = !matches!(&source, Source::Replay { .. });
        let mut replay = Replay::default();
        replay.follow_live = follow_live;
        self.tabs.push(Tab {
            id,
            source,
            replay,
            geometry: Geometry::default(),
            viewport: None,
            data: None,
            pinned: true,
            closing: false,
        });
        self.focus(id);
        self.reveal_tab = Some(id);
        id
    }

    pub fn focus(&mut self, id: u64) {
        if let Some(tab) = self.tabs.iter().find(|tab| tab.id == id) {
            self.active = Some(id);
            if matches!(tab.source, Source::Replay { .. }) {
                self.last_replay = Some(id);
            }
        }
    }

    pub fn close(&mut self, id: u64) {
        if let Some(tab) = self.tab_mut(id) {
            match &mut tab.source {
                Source::Usb(live) if live.active() => {
                    live.stop();
                    tab.closing = true;
                    return;
                }
                Source::Simulation(sim) if sim.building() => return,
                _ => {}
            }
        }
        let Some(index) = self.tabs.iter().position(|tab| tab.id == id) else {
            return;
        };
        self.tabs.remove(index);
        if self.last_replay == Some(id) {
            self.last_replay = self
                .tabs
                .iter()
                .rev()
                .find(|tab| matches!(tab.source, Source::Replay { .. }))
                .map(|tab| tab.id);
        }
        if self.active == Some(id) {
            self.active = None;
            if let Some(neighbor) = self.tabs.get(index.min(self.tabs.len().saturating_sub(1))) {
                self.focus(neighbor.id);
            }
        }
    }

    pub fn tab_mut(&mut self, id: u64) -> Option<&mut Tab> {
        self.tabs.iter_mut().find(|tab| tab.id == id)
    }

    pub fn recording(&self) -> Option<(&Arc<Loaded>, usize)> {
        let tab = self
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == self.last_replay)?;
        match &tab.source {
            Source::Replay { run, index } => Some((run, *index)),
            _ => None,
        }
    }

    pub fn usb_active(&self) -> bool {
        self.tabs
            .iter()
            .any(|tab| matches!(&tab.source, Source::Usb(live) if live.active()))
    }

    pub fn sims(&mut self) -> impl Iterator<Item = &mut Sim> {
        self.tabs
            .iter_mut()
            .filter_map(|tab| match &mut tab.source {
                Source::Simulation(sim) => Some(sim),
                _ => None,
            })
    }

    fn statuses(&self) -> Vec<SessionStatus> {
        self.tabs
            .iter()
            .map(|tab| SessionStatus {
                id: tab.id,
                title: tab.title(),
                kind: tab.source.kind(),
            })
            .collect()
    }
}
