//! Floating viewport controls, anchored above the view cube.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Button, ButtonVariants},
    popover::Popover,
};

use super::display::DisplayMenu;
use crate::{
    shell::{commands::Command, context_menus::command, popup_menus, Hub},
    theme::Palette,
    ui::icons::icon,
};

impl Hub {
    pub(crate) fn scene_tools(
        &mut self,
        id: u64,
        compact: bool,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        if self.model.replay(id).is_none() {
            return div();
        }
        let display = |label: &'static str, glyph| {
            let menu = DisplayMenu {
                id,
                p,
                owner: cx.entity().downgrade(),
            };
            Popover::new((label, id))
                .anchor(Anchor::TopRight)
                .appearance(false)
                .trigger(
                    Button::new((glyph, id))
                        .ghost()
                        .h(crate::theme::ui_px(32.))
                        .child(icon(glyph, p.text))
                        .when(!compact, |el| el.child(label))
                        .child(icon("down", p.dim))
                        .tooltip(label)
                        .accessibility_label(label),
                )
                .on_open_change(cx.listener(|hub, open, _, _| {
                    if *open {
                        hub.release_held_input();
                    }
                }))
                .content(move |_, w, cx| menu.panel(w, cx))
        };
        div()
            .flex()
            .items_center()
            .rounded_md()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .occlude()
            .when(
                self.driver_id().is_none()
                    && self.model.field.tabs.iter().any(|tab| {
                        tab.id == id
                            && !tab.detached
                            && matches!(tab.source, super::Source::Simulation(_))
                    }),
                |row| {
                    row.child(
                        crate::ui::Button::Secondary
                            .component(("fullscreen-sim", id), true, p)
                            .h(crate::theme::ui_px(40.))
                            .child(icon("maximize", p.text))
                            .accessibility_label("Fullscreen simulation")
                            .tooltip("Fullscreen simulation")
                            .on_click(cx.listener(move |hub, _, w, cx| {
                                hub.model.field.focus(id);
                                hub.toggle_driver_view(w, cx);
                            })),
                    )
                },
            )
            .when(
                Command::ExportBlender(Some(id)).enabled(self) && self.driver_id().is_none(),
                |el| {
                    el.child(popup_menus::popup_button(
                        Button::new(("field-export", id))
                            .accessibility_label("Export")
                            .tooltip("Export recording")
                            .when_else(
                                compact,
                                |el| el.child(icon("export", p.text)),
                                |el| el.label("Export"),
                            )
                            .child(icon("down", p.dim)),
                        Anchor::TopRight,
                        move |hub| {
                            let mut items = vec![command(
                                "Render MP4 in Blender…",
                                Some("export"),
                                None,
                                Command::ExportBlender(Some(id)),
                            )];
                            if Command::ExportRecordingReport(id).enabled(hub) {
                                items.push(command(
                                    "Run report…",
                                    Some("export"),
                                    None,
                                    Command::ExportRecordingReport(id),
                                ));
                            }
                            items
                        },
                        p,
                        cx,
                    ))
                },
            )
            .when(id != 0, |el| el.child(display("Gizmos", "layers")))
            .child(popup_menus::popup_button(
                Button::new(("field-view", id))
                    .label("View")
                    .child(icon("down", p.dim)),
                Anchor::TopRight,
                move |hub| hub.viewport_view_dropdown_items(id),
                p,
                cx,
            ))
    }
}
