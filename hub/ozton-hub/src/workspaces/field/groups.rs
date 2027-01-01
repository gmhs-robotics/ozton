//! The selected tab in each pane stays in place when keyboard focus changes.
use std::{collections::HashSet, sync::Arc};

use super::{Source, SplitMode, Tab, Workspace};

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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::tasks::Loaded;

    fn replay(field: &mut Workspace) -> u64 {
        field.add(Source::Replay {
            run: Arc::new(Loaded::placeholder("test run #1.log".into())),
            index: 0,
            loader: None,
        })
    }

    #[test]
    fn selecting_tabs_and_rotating_the_split_preserves_each_group() {
        let mut field = Workspace::default();
        let a = replay(&mut field);
        let b = replay(&mut field);
        let c = replay(&mut field);
        field.set_split(Some(b), SplitMode::SplitRight);
        assert_eq!(field.visible(), [c, b]);
        let d = replay(&mut field);
        assert_eq!(field.visible(), [c, d]);
        field.focus(a);
        field.focus(b);
        field.set_split(None, SplitMode::SplitBelow);
        assert_eq!(field.visible(), [a, b]);
        field.close(a);
        assert_eq!(field.visible(), [c, b]);
        field.close(b);
        assert_eq!(field.visible(), [c, d]);
        field.close(d);
        assert_eq!(field.visible(), [c]);
        assert_eq!(field.split_mode(), SplitMode::Single);
    }

    #[test]
    fn detached_tabs_cannot_replace_the_main_selection() {
        let mut field = Workspace::default();
        let a = replay(&mut field);
        let b = replay(&mut field);
        field.set_split(Some(b), SplitMode::SplitBelow);
        field.set_detached(b, true);
        field.focus(b);
        assert_eq!(field.active, Some(a));
        assert_eq!(field.last_replay, Some(a));
        assert_eq!(field.visible(), [a]);
        assert_eq!(field.attached().count(), 1);
        field.set_detached(a, true);
        assert!(field.visible().is_empty());
        assert!(field.active.is_none());
        field.set_detached(b, false);
        field.close(a);
        assert_eq!(field.visible(), [b]);
        assert_eq!(field.active, Some(b));
    }

    #[test]
    fn splitting_a_lone_replay_keeps_its_position_and_shares_the_recording() {
        let mut field = Workspace::default();
        let a = replay(&mut field);
        field.tab_mut(a).unwrap().replay.seek(4.5);
        field.set_split(Some(a), SplitMode::SplitBelow);
        let b = field.active.unwrap();
        assert_eq!(field.split_mode(), SplitMode::SplitBelow);
        assert_eq!(field.visible(), [a, b]);
        assert_eq!(field.tabs[1].replay.t, 4.5);
        let run = |id| match &field.tabs.iter().find(|tab| tab.id == id).unwrap().source {
            Source::Replay { run, .. } => Arc::clone(run),
            _ => unreachable!(),
        };
        assert!(Arc::ptr_eq(&run(a), &run(b)));
        let c = field.new_view_of(b).unwrap();
        assert_eq!(field.visible(), [c, b]);
        field.set_split(Some(a), SplitMode::Single);
        assert_eq!(field.visible(), [a]);
        assert_eq!(field.attached().count(), 3);
    }

    #[test]
    fn detached_controller_selection_does_not_change_the_main_pane() {
        let mut field = Workspace::default();
        let main = replay(&mut field);
        let sim = field.add(Source::Simulation(Default::default()));
        field.set_detached(sim, true);
        field.select_simulation(sim);
        assert_eq!(field.input_target(), Some(sim));
        assert_eq!(field.visible(), [main]);
        field.focus(main);
        assert_eq!(field.input_target(), Some(main));
    }
}
