use super::{Data, Source, Workspace};
impl Workspace {
    pub(crate) fn last_live_view(&self, id: u64) -> bool {
        self.tabs.iter().find(|t| t.id == id).is_some_and(|tab| {
            (tab.source.streaming()
                || self
                    .recording_status(id)
                    .is_some_and(|(_, active, _)| active))
                && !self.tabs.iter().any(|t| t.id != id && t.input == tab.input)
        })
    }

    pub(crate) fn keep_running(&mut self, id: u64) {
        if let Some(tab) = self.tab_mut(id) {
            tab.background = true;
            tab.detached = false;
            self.leave_group(id);
        }
    }

    pub(in crate::workspaces::field) fn commit_draft(&mut self) -> Result<(), crate::HubError> {
        let source = self.draft.take().ok_or("Setup cancelled")?;
        self.attach(source)?;
        Ok(())
    }
    pub(crate) fn configure(&mut self, source: Source) {
        if matches!(source, Source::Simulation(_)) && self.active.is_some() {
            // The command palette can start a private simulation from a live session.
            self.begin_live();
        }
        self.draft = Some(source);
        self.select_inspector(0);
    }

    pub(in crate::workspaces::field) fn choosing_field(&self) -> bool {
        self.active.is_none()
            && !self.choosing_sources
            && matches!(self.draft, None | Some(Source::Simulation(_)))
    }

    pub(in crate::workspaces::field) fn draft_layout(&self) -> crate::scene::FieldLayout {
        self.draft_layout
            .unwrap_or(crate::scene::FieldLayout::Match)
    }

    pub(crate) fn set_draft_layout(&mut self, layout: crate::scene::FieldLayout) {
        if self.choosing_field() {
            self.draft_layout = Some(layout);
        }
    }

    pub(crate) fn begin_live(&mut self) {
        self.set_split(None, super::super::SplitMode::Single);
        self.active = None;
        self.draft = None;
        self.draft_layout = None;
        self.choosing_sources = false;
        self.tiled = false;
        self.comparison.open = false;
        self.inspector_tab = 0;
    }

    pub(in crate::workspaces::field) fn session_phone(&self, publisher: &str) -> Option<u64> {
        let active = self.tabs.iter().find(|tab| Some(tab.id) == self.active)?;
        let session = self.sessions.inputs.get(&active.input)?.session;
        self.tabs
            .iter()
            .find(|tab| {
                matches!(&tab.source, Source::Camera(view) if view.publisher == publisher)
                    && self
                        .sessions
                        .inputs
                        .get(&tab.input)
                        .is_some_and(|input| input.session == session)
            })
            .map(|tab| tab.id)
    }

    pub(crate) fn attach(&mut self, source: Source) -> Result<u64, crate::HubError> {
        self.admission(source.provider().ok_or("A view is not a source")?)?;
        let session = self.active.and_then(|id| self.session_id(id));
        self.select_inspector(0);
        let id = self.mount(source, session);
        if let Some(session) = self.session_id(id) {
            self.show_overview(session);
        }
        Ok(id)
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
            self.sessions.insert(new, self.session_id(id));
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
        self.bind_layout(id);
    }
}
