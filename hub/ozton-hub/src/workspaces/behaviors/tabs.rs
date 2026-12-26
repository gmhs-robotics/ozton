use gpui_component::{
    tab::{Tab, TabBar},
    Sizable as _, Size,
};

use super::*;
use crate::{
    shell::commands::Command,
    ui::{icons::icon_sized, tooltip, ButtonSize},
};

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
        let mut bar = TabBar::new("behavior-tabs")
            .underline()
            .with_size(Size::Large)
            .max_width(px(240.))
            .border_b_1()
            .border_color(p.border)
            .bg(p.bg);
        for (i, name) in e.names().cloned().enumerate() {
            let right = name.clone();
            let delete_name = name.clone();
            let active = e.name == name;
            let close = Button::Quiet
                .component_sized(("delete-behavior-tab", i), ButtonSize::IconSm, true, p)
                .accessibility_label("Delete profile")
                .tooltip("Delete profile")
                .child(icon_sized("close", p.muted, 13.))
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
            let item = Tab::new()
                .label(name.clone())
                .prefix(icon_sized(
                    "nodes",
                    if active { p.accent } else { p.muted },
                    15.,
                ))
                .suffix(close)
                .tooltip(tooltip(name.clone()))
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
            bar = bar.child(item).when(active, |bar| bar.selected_index(i));
        }

        let new_btn = Button::Quiet
            .component_sized(
                "new-behavior",
                if compact {
                    ButtonSize::IconSm
                } else {
                    ButtonSize::Sm
                },
                true,
                p,
            )
            .child(icon_sized("plus", p.muted, 13.))
            .when(!compact, |button| button.child("New profile"))
            .accessibility_label("New profile")
            .tooltip("New profile")
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::NewProfile), w, cx);
            }));

        let reload_btn = Button::Quiet
            .component_sized(
                "reload-behavior",
                if compact {
                    ButtonSize::IconSm
                } else {
                    ButtonSize::Sm
                },
                true,
                p,
            )
            .child(icon_sized("refresh", p.muted, 13.))
            .when(!compact, |button| button.child("Reload"))
            .accessibility_label("Reload profiles")
            .tooltip("Reload profiles")
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::ReloadProfiles), w, cx);
            }));

        div().flex_none().child(
            bar.suffix(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .pr_2()
                    .child(new_btn)
                    .child(reload_btn),
            ),
        )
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
