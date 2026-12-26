//! Blender-inspired in-canvas floating controls for the Behaviors node editor.

use super::*;
use crate::{
    app::keybindings::ShortcutAction,
    theme::mono_font,
    ui::{icons::icon_sized, ButtonGroup, ButtonSize},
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
            .builder("add-node", p)
            .size(ButtonSize::Sm)
            .joined()
            .left_icon("plus")
            .when(!compact, |b| b.label("Add node"))
            .aria_label("Add node")
            .tooltip_with_kbd(
                "Add node",
                self.model
                    .prefs
                    .keybindings
                    .display_for(ShortcutAction::AddNode),
            )
            .into_div()
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                let v = &mut h.model.behaviors.view;
                if v.menu.is_some() {
                    v.cancel();
                } else {
                    v.open_menu(v.size() * 0.5);
                }
                cx.notify();
            }));

            let arrange_btn = Button::Quiet
                .builder("arrange", p)
                .size(ButtonSize::Sm)
                .joined()
                .left_icon("nodes")
                .when(!compact, |b| b.label("Arrange"))
                .aria_label("Arrange nodes")
                .tooltip("Arrange nodes")
                .into_div()
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.model.behaviors.view.cancel();
                    h.model.behaviors.arrange();
                    cx.notify();
                }));

            let fit_btn = Button::Quiet
                .builder("fit", p)
                .size(ButtonSize::Sm)
                .joined()
                .left_icon("corner")
                .when(!compact, |b| b.label("Fit"))
                .aria_label("Fit all")
                .tooltip_with_kbd(
                    "Fit all",
                    self.model
                        .prefs
                        .keybindings
                        .display_for(ShortcutAction::FitView),
                )
                .into_div()
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    h.model.behaviors.view.cancel();
                    h.model.behaviors.fit();
                    cx.notify();
                }));

            island = island.child(
                ButtonGroup::new(p)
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
        .builder("save-graphs", p)
        .size(ButtonSize::Sm)
        .enabled(can_save)
        .left_icon("check")
        .when(!compact, |b| b.label("Save"))
        .aria_label("Save profiles")
        .tooltip_with_kbd(
            "Save profiles",
            self.model
                .prefs
                .keybindings
                .display_for(ShortcutAction::SaveChanges),
        )
        .into_div()
        .when(can_save, |el| {
            el.on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                h.model.behaviors.view.cancel();
                match h.model.behaviors.save() {
                    Ok(()) => h.model.succeed("Behavior profiles saved"),
                    Err(err) => h.model.fail(err),
                }
                cx.notify();
            }))
        });

        let start_btn = (if start_mode {
            Button::Selected
        } else {
            Button::Quiet
        })
        .builder("start-position", p)
        .size(ButtonSize::Sm)
        .left_icon("robot")
        .when(!compact, |b| b.label("Robot start"))
        .aria_label("Robot start")
        .aria_selected(start_mode)
        .tooltip(if start_mode {
            "Edit node properties"
        } else {
            "Place robot start"
        })
        .into_div()
        .on_click(cx.listener(|h, _, w, cx| {
            h.focus.focus(w, cx);
            h.context_menu = None;
            let e = &mut h.model.behaviors;
            e.view.cancel();
            e.preview.start = !e.preview.start;
            e.hide_properties = false;
            cx.notify();
        }));

        island = island.child(save_btn).child(start_btn);

        if enabled && board_width >= 400. {
            let zoom_btn = Button::Quiet
                .builder("behavior-zoom-reset", p)
                .size(ButtonSize::Sm)
                .label(format!("{:.0}%", zoom * 100.))
                .aria_label("Reset zoom to 100%")
                .tooltip("Reset zoom to 100%")
                .into_div()
                .font_family(mono_font())
                .text_size(ui_px(11.5))
                .text_color(p.dim)
                .on_click(cx.listener(|h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.context_menu = None;
                    let v = &mut h.model.behaviors.view;
                    let center = v.size() * 0.5;
                    let factor = 1.0 / v.zoom.max(0.08);
                    v.zoom_at(center, factor);
                    v.zoom = 1.0;
                    cx.notify();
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
            .builder("properties", p)
            .size(if show_label {
                ButtonSize::Sm
            } else {
                ButtonSize::IconSm
            })
            .left_icon(if hidden { "side" } else { "right" })
            .when(show_label, |b| b.label("Properties"))
            .aria_label(if hidden {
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
            .into_div()
            .bg(p.panel.opacity(0.94))
            .shadow_md()
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.context_menu = None;
                let e = &mut h.model.behaviors;
                e.hide_properties = !e.hide_properties;
                cx.notify();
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
