//! Record one edit per completed gesture. Save points stay independent of undo.
use super::{Editor, Library};

#[derive(Default)]
pub(super) struct History {
    past: Vec<Snapshot>,
    current: Option<Snapshot>,
    future: Vec<Snapshot>,
}

struct Snapshot {
    library: Library,
    profile: String,
    selection: String,
}

impl Editor {
    pub fn checkpoint(&mut self) {
        if self.view.dragging() {
            return;
        }
        if let Some(current) = &mut self.history.current {
            if current.library == self.draft {
                current.profile.clone_from(&self.name);
                current.selection.clone_from(&self.selected);
                return;
            }
        }
        let next = Snapshot {
            library: self.draft.clone(),
            profile: self.name.clone(),
            selection: self.selected.clone(),
        };
        if let Some(previous) = self.history.current.replace(next) {
            self.history.past.push(previous);
        }
        self.history.future.clear();
    }

    pub fn undo(&mut self) {
        self.step_history(false);
    }

    pub fn redo(&mut self) {
        self.step_history(true);
    }

    fn step_history(&mut self, forward: bool) {
        if self.view.dragging() {
            return;
        }
        self.checkpoint();
        let history = &mut self.history;
        let (from, to) = if forward {
            (&mut history.future, &mut history.past)
        } else {
            (&mut history.past, &mut history.future)
        };
        let Some(next) = from.pop() else { return };
        self.view.cancel();
        if self.name != next.profile {
            self.view = Default::default();
        }
        self.renaming = false;
        self.draft.clone_from(&next.library);
        self.name.clone_from(&next.profile);
        self.selected.clone_from(&next.selection);
        self.preview = Default::default();
        self.notice.clear();
        if let Some(previous) = history.current.replace(next) {
            to.push(previous);
        }
    }
}
