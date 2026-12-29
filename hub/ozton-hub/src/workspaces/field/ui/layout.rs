//! Session tiling and comparison commands.
use super::super::{SplitMode, Workspace};

impl Workspace {
    pub(crate) fn is_tiled(&self) -> bool {
        self.tiled
    }

    pub(crate) fn toggle_tiling(&mut self) {
        let tiled = !self.tiled;
        self.set_split(None, SplitMode::Single);
        self.tiled = tiled;
    }

    pub(crate) fn is_pinned(&self, id: u64) -> bool {
        self.tabs.iter().any(|tab| tab.id == id && tab.pinned)
    }

    pub(crate) fn toggle_pin(&mut self, id: u64) {
        if let Some(tab) = self.tab_mut(id) {
            tab.pinned = !tab.pinned;
        }
    }

    pub(crate) fn open_comparison(&mut self) {
        self.inspector_open = Some(true);
        self.comparison.open = true;
    }

    pub(crate) fn comparing_poses(&self) -> bool {
        self.comparison.open
    }

    pub(crate) fn select_inspector(&mut self, index: usize) {
        self.comparison.open = false;
        self.inspector_open = Some(true);
        self.inspector_tab = index;
    }
}
