use std::sync::Arc;

use super::{Data, Loaded, Source, StreamingRun, Workspace};
impl Workspace {
    pub(crate) fn last_live_view(&self, id: u64) -> bool {
        self.tabs.iter().find(|t| t.id == id).is_some_and(|tab| {
            tab.source.streaming() && !self.tabs.iter().any(|t| t.id != id && t.input == tab.input)
        })
    }

    pub(crate) fn keep_running(&mut self, id: u64) {
        if let Some(tab) = self.tab_mut(id) {
            tab.background = true;
            tab.detached = false;
            self.leave_group(id);
        }
    }

    pub(crate) fn attach_recording(&mut self, view: u64, path: std::path::PathBuf) {
        let Some(input) = self.tab_mut(view).map(|t| t.input) else {
            return;
        };
        let id = self.add(Source::Replay {
            run: Arc::new(Loaded::placeholder(path.clone())),
            index: 0,
            loader: Some(StreamingRun::start(path, false)),
        });
        self.sessions.join(input, id);
        self.focus(view);
    }

    pub(crate) fn begin_live(&mut self) {
        self.set_split(None, super::super::SplitMode::Single);
        self.active = None;
        self.live_setup = true;
    }

    pub(crate) fn attach(&mut self, source: Source) -> u64 {
        let parent = self.active.and_then(|id| self.tab_mut(id).map(|t| t.input));
        let id = self.add(source);
        if let Some(parent) = parent {
            self.sessions.join(parent, id);
        }
        id
    }

    // Exactly one view holds the control lease. Move it before destroying that view.
    pub(in crate::workspaces::field) fn release_view(&mut self, id: u64) -> bool {
        let Some(index) = self.tabs.iter().position(|t| t.id == id) else {
            return false;
        };
        let input = self.tabs[index].input;
        let Some(next) = self
            .tabs
            .iter()
            .position(|t| t.id != id && t.input == input)
        else {
            return false;
        };
        if !matches!(self.tabs[index].source, Source::Shared { .. })
            && matches!(self.tabs[next].source, Source::Shared { .. })
        {
            let lease = std::mem::replace(
                &mut self.tabs[index].source,
                Source::Shared {
                    title: String::new(),
                    live: false,
                },
            );
            self.tabs[next].source = lease;
            self.tabs[next].controls = self.tabs[index].controls.take();
        }
        self.remove_tab(id);
        true
    }

    pub(crate) fn select_recording_session(&mut self, id: u64, index: usize) {
        let Some(tab) = self.tabs.iter().find(|t| t.id == id) else {
            return;
        };
        if !matches!(&tab.source,Source::Replay{run,index:current,..} if index<run.sessions.len() && *current!=index)
        {
            return;
        }
        let old = tab.input;
        if self.tabs.iter().any(|t| t.id != id && t.input == old) {
            self.next_id += 1;
            let new = self.next_id;
            self.sessions.insert(new);
            self.sessions.join(old, new);
            if let Some(view) = self.tab_mut(id) {
                view.input = new;
            }
        } else {
            let session = self.sessions.inputs[&old].session;
            if let Some(input) = self.sessions.inputs.get_mut(&old) {
                input.clock = None;
            }
            self.sessions.ensure_origin(session);
        }
        let Some(tab) = self.tab_mut(id) else { return };
        tab.select_recording_session(index);
        tab.data = tab.telemetry().map(Data::Telemetry);
    }
}
