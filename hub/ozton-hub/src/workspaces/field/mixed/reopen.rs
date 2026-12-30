//! Opening a mixed OZLOG mounts all producer epochs from the same immutable file.
use std::{collections::BTreeMap, sync::Arc};

use super::{Loaded, Source, Workspace};

impl Workspace {
    pub(in crate::workspaces::field) fn reopen_inputs(&mut self, id: u64, run: Arc<Loaded>) {
        let Some(primary) = self.tab_mut(id).map(|t| t.input) else {
            return;
        };
        let active = self.active;
        let session = self.sessions.inputs[&primary].session;
        let mut entities = BTreeMap::new();
        let existing = self
            .sessions
            .inputs
            .values()
            .filter(|i| i.session == session)
            .count()
            > 1;
        for (index, history) in run.sessions.iter().enumerate() {
            let Some(info) = &history.input else {
                continue;
            };
            let input = if index == 0 {
                primary
            } else {
                let view = self.add(Source::Replay {
                    run: run.clone(),
                    index,
                    loader: None,
                });
                let Some(tab) = self.tab_mut(view) else {
                    continue;
                };
                tab.data = tab.telemetry().map(super::Data::Telemetry);
                tab.input
            };
            let Some(metadata) = self.sessions.inputs.get_mut(&input) else {
                continue;
            };
            metadata.session = session;
            metadata.entity = *entities.entry(&info.entity).or_insert(metadata.entity);
            // Attaching to another timeline still needs an explicit clock link.
            metadata.clock = if existing { None } else { info.clock };
        }
        if let Some(active) = active {
            self.focus(active);
        }
    }
}
