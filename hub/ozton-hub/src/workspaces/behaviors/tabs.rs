use super::*;
use crate::{
    shell::commands::Command,
    ui::{ButtonSize, TabBar, TabItem},
};

const TAB_BAR_HEIGHT: f32 = 44.;

pub(super) fn delete_profile(e: &mut behaviors::Editor, target: &str) {
    if e.name == target {
        e.delete_tab();
        return;
    }
    let previous = e.name.clone();
    let selected = e.selected.clone();
    let bounds = e.view.bounds;
    let offset = e.view.offset;
    let zoom = e.view.zoom;
    e.select(target.to_owned());
    e.delete_tab();
    if !previous.is_empty() && e.names().any(|n| n == &previous) {
        e.select(previous);
        e.selected = selected;
        e.view.bounds = bounds;
        e.view.offset = offset;
        e.view.zoom = zoom;
    }
}

impl Hub {
    pub(super) fn behavior_tabs(&self, compact: bool, p: Palette, cx: &Context<Self>) -> Div {
        let e = &self.model.behaviors;
        let mut bar = TabBar::new("behavior-tabs", p)
            .height(TAB_BAR_HEIGHT)
            .bg(p.bg);
        for (i, name) in e.names().cloned().enumerate() {
            let right = name.clone();
            let delete_name = name.clone();
            let active = e.name == name;
            let close = Button::Quiet
                .builder(("delete-behavior-tab", i), p)
                .size(ButtonSize::IconSm)
                .left_icon("close")
                .aria_label("Delete profile")
                .tooltip("Delete profile")
                .into_div()
                .on_click(cx.listener(move |h, _, w, cx| {
                    cx.stop_propagation();
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.dispatch(
                        Command::Behavior(BehaviorCommand::DeleteProfile(delete_name.clone())),
                        w,
                        cx,
                    );
                }));
            let item = TabItem::new(("behavior-profile", i), name.clone(), active, p)
                .height(TAB_BAR_HEIGHT)
                .icon("nodes")
                .max_label_width(184.)
                .tooltip(name.clone())
                .close_button(close)
                .into_div()
                .when(active, |el| el.bg(p.raised))
                .on_click(cx.listener(move |h, event: &ClickEvent, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.dispatch(
                        Command::Behavior(BehaviorCommand::SelectProfile {
                            name: name.clone(),
                            rename: event.click_count() == 2,
                        }),
                        w,
                        cx,
                    );
                }))
                .on_mouse_down(
                    MouseButton::Right,
                    cx.listener(move |h, event: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        h.focus.focus(w, cx);
                        h.model.behaviors.view.cancel();
                        let items = h.behavior_tab_menu_items(right.clone());
                        h.open_context_menu(event.position, items, w, cx);
                    }),
                );
            bar = bar.tab(item);
        }

        let new_btn = Button::Quiet
            .builder("new-behavior", p)
            .size(if compact {
                ButtonSize::IconSm
            } else {
                ButtonSize::Sm
            })
            .left_icon("plus")
            .when(!compact, |b| b.label("New profile"))
            .aria_label("New profile")
            .tooltip("New profile")
            .into_div()
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::NewProfile), w, cx);
            }));

        let reload_btn = Button::Quiet
            .builder("reload-behavior", p)
            .size(if compact {
                ButtonSize::IconSm
            } else {
                ButtonSize::Sm
            })
            .left_icon("refresh")
            .when(!compact, |b| b.label("Reload"))
            .aria_label("Reload profiles")
            .tooltip("Reload profiles")
            .into_div()
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::ReloadProfiles), w, cx);
            }));

        bar.trailing(new_btn).trailing(reload_btn).into_div()
    }
}

#[cfg(test)]
mod tests {
    use super::delete_profile;
    use crate::sim::behaviors;

    #[test]
    fn deleting_inactive_profile_keeps_active_profile_and_zoom() {
        let mut e = behaviors::Editor::default();
        e.new_tab(false);
        let first = e.name.clone();
        e.new_tab(false);
        let second = e.name.clone();
        e.view.zoom = 1.4;

        delete_profile(&mut e, &first);

        assert_eq!(e.name, second);
        assert_eq!(e.view.zoom, 1.4);
        assert_eq!(e.names().count(), 1);
    }
}
