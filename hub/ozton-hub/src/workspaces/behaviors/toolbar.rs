//! Blender-inspired in-canvas floating controls for the Behaviors node editor.

use super::*;
use crate::{
    app::keybindings::ShortcutAction,
    shell::commands::{BehaviorCommand, Command},
    theme::mono_font,
    ui::{icons::icon_sized, ButtonSize},
};

impl Hub {
    /// Compact bottom-center floating toolbar island inside the node canvas.
    pub(super) fn floating_node_toolbar(
        &self,
        board_width: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let editor = &self.model.behaviors;
        let enabled = !editor.name.is_empty();
        let dirty = editor.dirty();
        let busy = self.model.busy();
        let can_save = dirty && !busy;
        let compact = board_width < 660.;
        let menu_open = editor.view.menu.is_some();
        let start_mode = editor.preview.start;
        let zoom = editor.view.zoom;

        let mut island = div()
            .id("behavior-floating-toolbar")
            .flex()
            .flex_none()
            .items_center()
            .gap_1p5()
            .p_1()
            .rounded_lg()
            .bg(p.panel.opacity(0.94))
            .border_1()
            .border_color(p.border)
            .shadow_lg()
            .occlude()
            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
            .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
            .on_scroll(|_, _, cx| cx.stop_propagation());

        if enabled {
            let add_btn = (if menu_open {
                Button::Selected
            } else {
                Button::Secondary
            })
            .icon_component("add-node", ButtonSize::Sm, true, p, "plus")
            .when(!compact, |b| b.child("Add node"))
            .accessibility_label("Add node")
            .tooltip(crate::ui::shortcut_hint(
                "Add node",
                self.model
                    .prefs
                    .keybindings
                    .display_for(ShortcutAction::AddNode),
            ))
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::ToggleAddMenu), w, cx);
            }));

            let arrange_btn = Button::Quiet
                .icon_component("arrange", ButtonSize::Sm, true, p, "nodes")
                .when(!compact, |b| b.child("Arrange"))
                .accessibility_label("Arrange nodes")
                .tooltip("Arrange nodes")
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.dispatch(Command::Behavior(BehaviorCommand::Arrange), w, cx);
                }));

            let fit_btn = Button::Quiet
                .icon_component("fit", ButtonSize::Sm, true, p, "corner")
                .when(!compact, |b| b.child("Fit"))
                .accessibility_label("Fit all")
                .tooltip(crate::ui::shortcut_hint(
                    "Fit all",
                    self.model
                        .prefs
                        .keybindings
                        .display_for(ShortcutAction::FitView),
                ))
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.dispatch(Command::Behavior(BehaviorCommand::Fit), w, cx);
                }));

            island = island.child(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .child(add_btn)
                    .child(arrange_btn)
                    .child(fit_btn),
            );
        }

        let save_btn = (if can_save {
            Button::Primary
        } else {
            Button::Quiet
        })
        .icon_component("save-graphs", ButtonSize::Sm, can_save, p, "check")
        .when(!compact, |b| b.child("Save"))
        .accessibility_label("Save profiles")
        .tooltip(crate::ui::shortcut_hint(
            "Save profiles",
            self.model
                .prefs
                .keybindings
                .display_for(ShortcutAction::SaveChanges),
        ))
        .when(can_save, |el| {
            el.on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::Save), w, cx);
            }))
        });

        let start_btn = (if start_mode {
            Button::Selected
        } else {
            Button::Quiet
        })
        .icon_component("start-position", ButtonSize::Sm, true, p, "robot")
        .when(!compact, |b| b.child("Robot start"))
        .accessibility_label("Robot start")
        .aria_selected(start_mode)
        .tooltip(if start_mode {
            "Edit node properties"
        } else {
            "Place robot start"
        })
        .on_click(cx.listener(|h, _, w, cx| {
            h.focus.focus(w, cx);
            h.context_menu = None;
            h.dispatch(
                Command::Behavior(BehaviorCommand::ToggleStartPlacement),
                w,
                cx,
            );
        }));

        island = island.child(save_btn).child(start_btn);

        if enabled && board_width >= 400. {
            let zoom_btn = Button::Quiet
                .component_sized("behavior-zoom-reset", ButtonSize::Sm, true, p)
                .label(format!("{:.0}%", zoom * 100.))
                .accessibility_label("Reset zoom to 100%")
                .tooltip("Reset zoom to 100%")
                .font_family(mono_font())
                .text_size(ui_px(11.5))
                .text_color(p.dim)
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.dispatch(Command::Behavior(BehaviorCommand::ResetZoom), w, cx);
                }));
            island = island
                .child(div().w_px().h(ui_px(18.)).bg(p.border))
                .child(zoom_btn);
        }

        div()
            .absolute()
            .bottom_3()
            .left_0()
            .right_0()
            .flex()
            .justify_center()
            .child(island)
    }

    /// Top-right Blender-style N-panel toggle inside the node canvas.
    pub(super) fn properties_toggle_button(
        &self,
        board_width: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let hidden = self.model.behaviors.hide_properties;
        let show_label = hidden && board_width >= 520.;
        let btn = Button::Secondary
            .icon_component(
                "properties",
                if show_label {
                    ButtonSize::Sm
                } else {
                    ButtonSize::IconSm
                },
                true,
                p,
                if hidden { "side" } else { "right" },
            )
            .when(show_label, |b| b.child("Properties"))
            .accessibility_label(if hidden {
                "Open properties"
            } else {
                "Collapse properties"
            })
            .aria_selected(!hidden)
            .tooltip(if hidden {
                "Open properties"
            } else {
                "Collapse properties"
            })
            .bg(p.panel.opacity(0.94))
            .shadow_md()
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.dispatch(Command::Behavior(BehaviorCommand::ToggleProperties), w, cx);
            }));

        div()
            .absolute()
            .top_3()
            .right_3()
            .occlude()
            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
            .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
            .on_scroll(|_, _, cx| cx.stop_propagation())
            .child(btn)
    }

    /// Transient in-canvas error pill shown only when a wire connection is rejected.
    pub(super) fn canvas_error_pill(&self, p: Palette) -> Option<Div> {
        let hint = &self.model.behaviors.view.hint;
        if hint.is_empty() {
            return None;
        }
        Some(
            div()
                .absolute()
                .bottom(ui_px(58.))
                .left_0()
                .right_0()
                .flex()
                .justify_center()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .px_3()
                        .py_1()
                        .rounded_md()
                        .bg(p.panel.opacity(0.96))
                        .border_1()
                        .border_color(p.danger)
                        .shadow_md()
                        .text_size(ui_px(11.5))
                        .text_color(p.danger)
                        .occlude()
                        .child(icon_sized("alert", p.danger, 13.))
                        .child(hint.clone()),
                ),
        )
    }
}
