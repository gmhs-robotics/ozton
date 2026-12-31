//! Opening a mixed OZLOG mounts all producer epochs from the same immutable file.
use std::{collections::BTreeMap, sync::Arc};

use super::{Source, Workspace};
use crate::app::tasks::Loaded;

impl Workspace {
    pub(in crate::workspaces::field) fn reopen_inputs(&mut self, id: u64, run: Arc<Loaded>) {
        let Some(primary) = self.tab_mut(id).map(|t| t.input) else {
            return;
        };
        let active = self.active;
        let mut entities = BTreeMap::new();
        for (index, history) in run.sessions.iter().enumerate() {
            let Some(info) = &history.input else {
                continue;
            };
            let input = if index == 0 {
                primary
            } else {
                let view = self.mount(
                    Source::Replay {
                        run: run.clone(),
                        index,
                        loader: None,
                    },
                    entities.get(&info.entity).copied(),
                );
                let Some(tab) = self.tab_mut(view) else {
                    continue;
                };
                tab.data = tab.telemetry().map(super::Data::Telemetry);
                tab.input
            };
            if let Some(metadata) = self.sessions.inputs.get_mut(&input) {
                if entities.insert(&info.entity, metadata.session).is_none() {
                    let session = self
                        .sessions
                        .open
                        .get(&metadata.session)
                        .filter(|state| !state.layout_selected);
                    let layout = info
                        .references
                        .get("operator_field")
                        .and_then(|name| crate::sim_events::field_layout(name));
                    if let (Some(session), Some(layout)) = (session, layout) {
                        session.layout.set(layout);
                    }
                }
                metadata.clock = info.clock;
            }
        }
        if let Some(active) = active {
            self.focus(active);
        }
    }
}
