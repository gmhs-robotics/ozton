use super::*;
use crate::{shell::Page, workspaces::settings::NAV_GROUPS};

fn adjacent<T: Copy + Eq>(items: &[T], current: T, forward: bool) -> Option<T> {
    let len = items.len();
    let index = match items.iter().position(|&item| item == current) {
        _ if len == 0 => return None,
        Some(i) if forward => (i + 1) % len,
        Some(i) => (i + len - 1) % len,
        None if forward => 0,
        None => len - 1,
    };
    Some(items[index])
}

impl Hub {
    pub(super) fn cycle_tab(&mut self, forward: bool, w: &mut Window, cx: &mut Context<Self>) {
        if self.settings.open {
            let sections: Vec<_> = NAV_GROUPS
                .iter()
                .flat_map(|group| group.sections.iter().copied())
                .collect();
            if let Some(section) = adjacent(&sections, self.settings.section, forward) {
                self.settings.runs_confirm_cleanup = false;
                self.jump_to_setting(section, None, w, cx);
            }
            return;
        }
        // Treat each Field session as one stop, so the bumpers never trap the
        // user in a multi-session workspace. Include the launcher without a project.
        let model = &self.model;
        let mut tabs = Vec::new();
        for page in Page::ALL {
            if page == Page::Field && !model.field.tabs.is_empty() {
                tabs.extend(model.field.tabs.iter().map(|tab| (page, Some(tab.id))));
            } else if page == Page::Robot || Command::Navigate(page).enabled(self) {
                tabs.push((page, None));
            }
        }
        let current = (
            model.page,
            model.field.active.filter(|_| model.page == Page::Field),
        );
        if let Some((page, id)) = adjacent(&tabs, current, forward) {
            self.focus.focus(w, cx);
            if let Some(id) = id {
                self.dispatch(Command::FocusTab(id), w, cx);
            } else if page == Page::Robot && self.model.project.is_none() {
                self.model.page = page;
            } else {
                self.dispatch(Command::Navigate(page), w, cx);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::adjacent;

    #[test]
    fn tabs_wrap_both_ways_and_recover_from_closed_selection() {
        let tabs = [11, 12, 13];
        assert_eq!(adjacent(&tabs, 11, false), Some(13));
        assert_eq!(adjacent(&tabs, 13, true), Some(11));
        assert_eq!(adjacent(&tabs, 12, false), Some(11));
        assert_eq!(adjacent(&tabs, 14, true), Some(11));
        assert_eq!(adjacent(&[], 14, true), None);
    }
}
