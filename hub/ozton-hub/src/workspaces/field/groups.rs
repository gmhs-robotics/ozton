//! The selected tab in each pane stays in place when keyboard focus changes.
use std::{collections::HashSet, sync::Arc};

use super::{Source, SplitMode, Tab, Workspace};

#[cfg(test)]
mod tests;

pub(super) struct Split {
    mode: SplitMode,
    selected: [u64; 2],
    // Attached tabs not listed here belong to the first pane.
    second: HashSet<u64>,
}

impl Split {
    fn side(&self, id: u64) -> usize {
        usize::from(self.second.contains(&id))
    }
}

impl Workspace {
    pub(crate) fn attached(&self) -> impl Iterator<Item = &Tab> {
        self.tabs
            .iter()
            .filter(|tab| !tab.detached && !tab.background)
    }

    pub(crate) fn split_mode(&self) -> SplitMode {
        self.split.as_ref().map_or(SplitMode::Single, |s| s.mode)
    }

    pub(crate) fn side(&self, id: u64) -> usize {
        self.split.as_ref().map_or(0, |s| s.side(id))
    }

    pub(crate) fn visible(&self) -> Vec<u64> {
        if let Some(split) = &self.split {
            return split.selected.to_vec();
        }
        self.attached()
            .filter(|tab| Some(tab.id) == self.active || self.tiled && tab.pinned)
            .map(|tab| tab.id)
            .collect()
    }

    pub fn focus(&mut self, id: u64) {
        let Some(tab) = self.tabs.iter_mut().find(|t| t.id == id && !t.detached) else {
            return;
        };
        tab.background = false;
        if self.active != Some(id) {
            self.draft = None;
        }
        if matches!(tab.source, Source::Replay { .. }) {
            self.last_replay = Some(id);
        }
        if let Some(split) = &mut self.split {
            let side = split.side(id);
            split.selected[side] = id;
        }
        self.detached_controller = None;
        self.active = Some(id);
    }

    pub(super) fn join_focused_group(&mut self, id: u64) {
        if let Some(split) = &mut self.split {
            if self.active == Some(split.selected[1]) {
                split.second.insert(id);
            }
        }
        self.focus(id);
    }

    pub(crate) fn can_split(&self, id: u64) -> bool {
        self.attached().any(|t| t.id != id || t.can_duplicate())
    }

    pub(crate) fn set_split(&mut self, target: Option<u64>, mode: SplitMode) {
        self.tiled = false;
        if mode == SplitMode::Single {
            self.split = None;
            if let Some(id) = target {
                self.focus(id);
            }
            return;
        }
        let Some(id) = target.or(self.active) else {
            return;
        };
        if !self.attached().any(|t| t.id == id) {
            return;
        }
        if let Some(split) = &mut self.split {
            split.mode = mode;
            self.focus(id);
            return;
        }
        let other = self
            .active
            .filter(|&active| active != id)
            .or_else(|| self.attached().find(|t| t.id != id).map(|t| t.id));
        if let Some(other) = other {
            let selected = if target.is_some() {
                [other, id]
            } else {
                [id, other]
            };
            self.split = Some(Split {
                mode,
                selected,
                second: HashSet::from([selected[1]]),
            });
            self.focus(id);
        } else {
            self.duplicate_into_split(id, mode);
        }
    }

    pub fn new_view_of(&mut self, id: u64) -> Option<u64> {
        self.duplicate_into_split(id, SplitMode::SplitRight)
    }

    fn duplicate_into_split(&mut self, id: u64, mode: SplitMode) -> Option<u64> {
        let tab = self.attached().find(|tab| tab.id == id)?;
        if !tab.can_duplicate() {
            return None;
        }
        let input = tab.input;
        let follow = tab.replay.follow_live;
        let source = match &tab.source {
            Source::Replay { run, index, .. } => Source::Replay {
                run: Arc::clone(run),
                index: *index,
                loader: None,
            },
            _ => Source::Shared {
                title: tab.title(),
                live: tab.source.streaming(),
            },
        };
        let time = tab.replay.t;
        // Opening a tab replaces only the selection of the focused group.
        self.focus(id);
        if let Some(split) = &self.split {
            self.focus(split.selected[1 - split.side(id)]);
        }
        let new_id = self.add(source);
        self.sessions.remove(new_id);
        let view = self.tab_mut(new_id)?;
        view.input = input;
        view.replay.seek(time);
        view.replay.follow_live = follow;
        self.bind_layout(new_id);
        self.split.get_or_insert_with(|| Split {
            mode,
            selected: [id, new_id],
            second: HashSet::from([new_id]),
        });
        self.tiled = false;
        Some(new_id)
    }

    pub(crate) fn set_detached(&mut self, id: u64, detached: bool) {
        let Some(tab) = self.tab_mut(id) else { return };
        if tab.detached == detached {
            return;
        }
        tab.detached = detached;
        if detached {
            self.leave_group(id);
        } else {
            self.join_focused_group(id);
        }
    }

    pub(super) fn leave_group(&mut self, id: u64) {
        let side = self.side(id);
        let mut next = self
            .attached()
            .filter(|t| self.side(t.id) == side)
            .min_by_key(|t| (t.id < id, t.id.abs_diff(id)))
            .map(|t| t.id);
        if let Some(split) = &mut self.split {
            split.second.remove(&id);
            if split.selected[side] == id {
                if let Some(next) = next {
                    split.selected[side] = next;
                } else {
                    next = Some(split.selected[1 - side]);
                    self.split = None;
                }
            }
        }
        if self.last_replay == Some(id) {
            let replay = self
                .attached()
                .filter(|t| matches!(t.source, Source::Replay { .. }))
                .last()
                .map(|t| t.id);
            self.last_replay = replay;
        }
        if self.active == Some(id) {
            self.active = None;
            if let Some(next) = next {
                self.focus(next);
            }
        }
    }
}
