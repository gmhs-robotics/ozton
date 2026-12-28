//! The controller map and action rows are two views of the same permutation.
use super::*;

fn description(action: PadButton) -> (&'static str, &'static str) {
    match action {
        South => (
            "Select",
            "Activate a control or hold to drag with the pointer.",
        ),
        East => ("Back", "Dismiss a menu, dialog or keyboard."),
        West => ("Keyboard", "Open or close the keyboard for a text field."),
        North => (
            "Quick actions",
            "Search Hub commands. Toggle Shift while typing.",
        ),
        LeftBumper => (
            "Previous tab",
            "Go back one tab or section. Delete while typing.",
        ),
        RightBumper => (
            "Next tab",
            "Advance one tab or section. Insert a space while typing.",
        ),
        LeftTrigger => ("Previous control", "Move focus to the previous control."),
        RightTrigger => ("Next control", "Move focus to the next control."),
    }
}

impl Hub {
    pub(super) fn binding_handles(&mut self, cx: &App) -> &[FocusHandle; 8] {
        self.settings
            .binding_focus
            .get_or_insert_with(|| PadButton::ALL.map(|_| cx.focus_handle().tab_stop(true)))
    }

    pub(in crate::workspaces::settings) fn focus_bindings(
        &mut self,
        window: &mut Window,
        cx: &mut App,
    ) {
        self.binding_handles(cx)[South as usize].focus(window, cx);
    }
    pub(crate) fn assign_controller_button(&mut self, button: PadButton) {
        if let Some(action) = self.settings.editing_button.take() {
            let bindings = &mut self.model.prefs.controller.bindings;
            if bindings.button(action) != button {
                bindings.swap(action, button);
                self.model.persist_preferences();
            }
        }
    }

    pub(super) fn binding_target(
        &self,
        el: Stateful<Div>,
        action: PadButton,
        g: Prompts,
        cx: &Context<Self>,
    ) -> Stateful<Div> {
        let button = g.bindings.button(action);
        el.cursor_pointer()
            .on_hover(cx.listener(move |hub, over: &bool, _, cx| {
                let hovered = &mut hub.settings.hovered_button;
                if *over || *hovered == Some(action) {
                    *hovered = over.then_some(action);
                    cx.notify();
                }
            }))
            .on_click(cx.listener(move |hub, _, _, cx| {
                if hub.settings.editing_button.is_some() {
                    hub.assign_controller_button(button);
                } else {
                    hub.settings.editing_button = Some(action);
                }
                cx.notify();
            }))
    }

    pub(super) fn binding_editor(
        &mut self,
        g: Prompts,
        width: f32,
        w: &Window,
        cx: &Context<Self>,
    ) -> Div {
        let p = g.p;
        let editing = self.settings.editing_button;
        let handles = self.binding_handles(cx).clone();
        let current = if w.last_input_was_keyboard() {
            PadButton::ALL
                .into_iter()
                .find(|&action| handles[action as usize].is_focused(w))
        } else {
            self.settings.hovered_button
        };
        let active = editing.or(current).unwrap_or(South);
        let stacked = width < 507.;
        let row_width = (width * 0.32).clamp(186., 264.);
        let map_width = if stacked { width } else { width - row_width };
        let columns = stacked && width >= 380.;
        let rows = div()
            .flex_none()
            .flex()
            .when_else(columns, |el| el.flex_wrap(), |el| el.flex_col())
            .justify_center()
            .bg(p.panel)
            .when_else(
                stacked,
                |el| el.w_full().border_t_1(),
                |el| el.w(ui_px(row_width)).border_r_1(),
            )
            .border_color(p.border)
            .children(PadButton::ALL.map(|action| {
                let (title, _) = description(action);
                let selected = action == active;
                let el = interactive(div().id(("pad-edit", action as usize)), p)
                    .track_focus(&handles[action as usize])
                    .when(columns, |el| el.w(relative(0.5)))
                    .role(Role::Button)
                    .aria_label(format!(
                        "Change {title}, currently {}",
                        g.label(g.bindings.button(action))
                    ))
                    .aria_selected(editing == Some(action))
                    .flex()
                    .items_center()
                    .justify_between()
                    .h(ui_px(if width < 640. { 40. } else { 46. }))
                    .px_3()
                    .border_l(ui_px(3.))
                    .border_color(p.accent.opacity(0.))
                    .text_color(p.text)
                    .font_weight(FontWeight::MEDIUM)
                    .when(selected, |el| {
                        el.bg(p.accent.opacity(0.1))
                            .border_color(p.accent)
                            .text_color(p.accent)
                    })
                    .hover(move |s| s.bg(p.accent.opacity(0.1)))
                    .child(title)
                    .child(g.glyph(action));
                self.binding_target(el, action, g, cx).a11y_disabled(false)
            }));
        let (title, detail) = description(active);
        let caption = div()
            // Reserve two lines at compact widths so hovering a longer
            // description doesn't move the diagram under the pointer.
            .when(map_width < 485., |el| el.min_h(ui_px(82.)))
            .flex()
            .flex_col()
            .items_center()
            .gap_1()
            .px_3()
            .pb_3()
            .text_center()
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .text_size(ui_px(15.))
                    .text_color(p.text)
                    .font_weight(FontWeight::SEMIBOLD)
                    .child(g.glyph(active))
                    .child(title),
            )
            .when_else(
                editing.is_some(),
                |el| {
                    el.text_color(p.accent)
                        .child("Press or click another button to swap, or the same one to cancel.")
                },
                |el| el.child(detail),
            );
        let map = div()
            .when_else(stacked, |el| el.w_full().flex_none(), |el| el.flex_1())
            .min_w_0()
            .flex()
            .flex_col()
            .items_center()
            .justify_center()
            .child(self.controller_diagram(
                g,
                active,
                (map_width - 24.).clamp(156., if stacked { 350. } else { 450. }),
                cx,
            ))
            .child(caption);
        div()
            .flex()
            .when(stacked, |el| el.flex_col())
            .flex_none()
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .overflow_hidden()
            .bg(p.deep)
            .children(if stacked { [map, rows] } else { [rows, map] })
    }
}
