//! Browse the same command catalog without requiring a search string.
use super::*;
use crate::{app::controller::PadButton, shell::Page, ui::Button};

impl Group {
    pub(super) const ALL: [Self; 11] = [
        Self::Navigate,
        Self::Project,
        Self::Devices,
        Self::Viewport,
        Self::Recordings,
        Self::Robot,
        Self::Behaviors,
        Self::Firmware,
        Self::Settings,
        Self::Appearance,
        Self::Terminal,
    ];
}

impl Hub {
    pub(super) fn default_action_group(&self) -> Group {
        if self.settings.open {
            return Group::Settings;
        }
        match self.model.page {
            Page::Robot if self.model.project.is_none() => Group::Project,
            Page::Field => {
                use crate::workspaces::field::Source;
                let field = &self.model.field;
                match field
                    .tabs
                    .iter()
                    .find(|tab| Some(tab.id) == field.active)
                    .map(|tab| &tab.source)
                {
                    Some(Source::Shared { .. } | Source::Replay { .. } | Source::Usb(_)) => {
                        Group::Recordings
                    }
                    Some(Source::Simulation(_)) => Group::Viewport,
                    Some(Source::Camera(_)) => Group::Devices,
                    None if self.model.project.is_some() => Group::Robot,
                    None => Group::Project,
                }
            }
            Page::Robot | Page::Calibration => Group::Robot,
            Page::Recordings => Group::Recordings,
            Page::Devices => Group::Devices,
            Page::Deploy => Group::Firmware,
            Page::Behaviors => Group::Behaviors,
        }
    }

    pub(in crate::shell) fn browse_actions(
        &mut self,
        forward: bool,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if !self.model.palette_open || self.picker.is_some() {
            return;
        }
        let items = catalog(self);
        let groups = std::iter::once(None)
            .chain(
                Group::ALL
                    .into_iter()
                    .filter(|&group| {
                        items.iter().any(|(item, enabled, _)| {
                            item.group == group && *enabled && item.command.enabled(self)
                        })
                    })
                    .map(Some),
            )
            .collect::<Vec<_>>();
        let i = groups
            .iter()
            .position(|&g| g == self.action_group)
            .unwrap_or(0);
        let offset = if forward { 1 } else { groups.len() - 1 };
        self.action_group = groups[(i + offset) % groups.len()];
        // Start the new list on its first enabled action and discard any
        // highlight left at the same row in the old group.
        let state = cx.new(|cx| CommandState::new(window, cx));
        state.update(cx, |s, cx| s.focus(window, cx));
        self.palette = Some(state);
        cx.notify();
    }

    pub(super) fn group_bar(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prompts = self.controller_prompts(p);
        let step = |next| {
            let (label, glyph, button) = if next {
                ("Next group", "arrow_right", PadButton::RightBumper)
            } else {
                ("Previous group", "back", PadButton::LeftBumper)
            };
            Button::Quiet
                .component(label, true, p)
                .accessibility_label(label)
                .tooltip(label)
                .tab_stop(false)
                .when_else(
                    self.using_gamepad(),
                    |el| el.child(prompts.glyph(button)),
                    |el| el.child(icon(glyph, p.muted)),
                )
                .on_click(cx.listener(move |hub, _, window, cx| {
                    hub.dispatch(Command::BrowseActions(next), window, cx);
                }))
        };
        div()
            .flex()
            .items_center()
            .justify_between()
            .px_2()
            .py_1()
            .border_b_1()
            .border_color(p.border)
            .child(step(false))
            .child(
                div()
                    .text_size(ui_px(14.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .child(self.action_group.map_or("All actions", Group::label)),
            )
            .child(step(true))
    }
}
