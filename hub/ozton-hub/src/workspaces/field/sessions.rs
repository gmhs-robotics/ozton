use gpui::{prelude::*, *};
use gpui_component::{
    button::Button as GpuiButton,
    tab::{Tab, TabBar},
    Sizable as _, Size,
};

use crate::{
    shell::{commands::Command, navigator::source_glyph, popup_menus::popup_button, Hub},
    theme::{ui_px, Palette},
    ui::{
        icons::{icon, icon_sized},
        tooltip, Button, ButtonSize,
    },
};

#[derive(Default)]
pub(crate) struct SessionStrip([Strip; 2]);

#[derive(Default)]
struct Strip {
    scroll: ScrollHandle,
    active: Option<u64>,
    width: f32,
}

impl Hub {
    fn session_recording_button(
        &self,
        view: u64,
        p: Palette,
        cx: &Context<Self>,
    ) -> Option<impl IntoElement> {
        use super::CaptureStatus;
        let field = &self.model.field;
        let (status, _, _) = field.recording_status(view)?;
        let (label, glyph, color, hint) = if self.model.project.is_none() {
            (
                "Preview only",
                "record",
                p.muted,
                "Open a project to record",
            )
        } else {
            match status {
                CaptureStatus::Recording => (
                    status.label(),
                    "record",
                    p.red,
                    "Recording automatically to project recordings · Pause and save",
                ),
                CaptureStatus::Saving => {
                    (status.label(), "save", p.muted, "Finishing the recording")
                }
                CaptureStatus::Paused | CaptureStatus::Saved => (
                    status.label(),
                    "save",
                    p.green,
                    "Open recording, show in folder or save a copy",
                ),
                CaptureStatus::Failed => (
                    status.label(),
                    "record",
                    p.danger,
                    field.capture_failure(view).unwrap_or("Recording failed"),
                ),
                CaptureStatus::Waiting => (
                    status.label(),
                    "record",
                    p.muted,
                    "Recording starts automatically with live data",
                ),
            }
        };
        let hint = match field.capture_path(view) {
            Some(path) => format!("{hint}\n{}", path.display()),
            None => hint.to_owned(),
        };
        Some(popup_button(
            GpuiButton::new(("record-session", view))
                .accessibility_label(label)
                .tooltip(hint)
                .child(icon(glyph, color))
                .child(label)
                .child(icon("down", p.dim)),
            Anchor::TopRight,
            move |hub| hub.session_recording_items(view),
            p,
            cx,
        ))
    }

    pub(crate) fn sessions(
        &mut self,
        selected: Option<u64>,
        width: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let field = &self.model.field;
        let controller = self.model.controller_target();
        let side = selected.map_or(0, |id| field.side(id));
        let detached = field
            .tabs
            .iter()
            .any(|t| Some(t.id) == selected && t.detached);
        let session = selected.and_then(|id| field.session_id(id));
        let overview = !detached && selected.is_some_and(|id| field.overview(id));
        let tabs = field.tabs.iter().filter(|tab| {
            if detached {
                Some(tab.id) == selected
            } else {
                !tab.detached
                    && !tab.background
                    && field.side(tab.id) == side
                    && field.session_id(tab.id) == session
            }
        });
        let strip = &mut self.session_strip.0[side];
        if !detached && (strip.active != selected || strip.width != width) {
            strip.width = width;
            strip.active = selected;
            if let Some(index) = tabs.clone().position(|t| Some(t.id) == selected) {
                strip
                    .scroll
                    .scroll_to_item(if overview { 0 } else { index + 1 });
            }
        }
        const ICON_INSET: f32 = 14.;
        let max_label_width = (width - 210.).clamp(64., 220.);
        let mut bar = TabBar::new(("sessions", side))
            .underline()
            .with_size(Size::Large)
            .bg(if detached || selected == field.active {
                p.bg
            } else {
                p.panel
            })
            .border_b_1()
            .border_color(p.border)
            .max_width(px(max_label_width + 58. + ICON_INSET))
            .when(!detached, |bar| bar.track_scroll(&strip.scroll));
        if let Some(session) = session.filter(|_| !detached) {
            bar = bar
                .child(
                    Tab::new()
                        .label("Overview")
                        .prefix(icon_sized("field", p.accent, 15.))
                        .on_click(cx.listener(move |hub, _, window, cx| {
                            hub.dispatch(Command::Overview(session), window, cx);
                        })),
                )
                .when(overview, |bar| bar.selected_index(0));
        }
        for (index, tab) in tabs.enumerate() {
            let id = tab.id;
            let active = !overview && Some(id) == selected;
            let focused = detached || Some(id) == field.active;
            let filename = tab.title();
            let title = tab.display_title();
            let close = Button::Quiet
                .component_sized(("close", id), ButtonSize::IconSm, true, p)
                .accessibility_label("Close source")
                .tooltip("Close source")
                .child(icon_sized("close", p.muted, 13.))
                .on_click(cx.listener(move |hub, _, w, cx| {
                    cx.stop_propagation();
                    if !detached {
                        hub.focus.focus(w, cx);
                    }
                    hub.dispatch(Command::CloseTab(id), w, cx);
                }));
            let item = Tab::new()
                .pl(ui_px(ICON_INSET))
                .label(title)
                .prefix(icon_sized(
                    if controller == Some(id) {
                        "controller"
                    } else {
                        source_glyph(&tab.source)
                    },
                    if focused { p.accent } else { p.muted },
                    15.,
                ))
                .suffix(close)
                .when(self.context_menu.is_none(), |item| {
                    item.tooltip(tooltip(filename))
                })
                .on_click(cx.listener(move |hub, _, w, cx| {
                    if !detached {
                        hub.focus.focus(w, cx);
                        hub.dispatch(Command::FocusTab(id), w, cx);
                    }
                }))
                .on_mouse_down(
                    MouseButton::Right,
                    cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        let items = hub.tab_menu_items(id);
                        hub.open_context_menu(e.position, items, w, cx);
                    }),
                );
            bar = bar.child(item).when(active, |bar| {
                bar.selected_index(index + usize::from(!detached))
            });
        }
        if detached {
            return div().flex_none().child(
                bar.suffix(
                    div()
                        .flex()
                        .items_center()
                        .children(
                            selected.and_then(|view| self.session_recording_button(view, p, cx)),
                        )
                        .child(
                            Button::Quiet
                                .component("reattach", true, p)
                                .accessibility_label("Move to main window")
                                .tooltip("Move to main window")
                                .child(icon("popout", p.muted))
                                .on_click(cx.listener(move |hub, _, w, cx| {
                                    if let Some(id) = selected {
                                        hub.dispatch(Command::DetachFieldTab(id, false), w, cx);
                                    }
                                })),
                        ),
                ),
            );
        }
        div().flex_none().min_w_0().overflow_hidden().child(
            bar.suffix(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .pr_2()
                    .capture_any_mouse_down(cx.listener(move |hub, _, _, cx| {
                        if let Some(id) = selected {
                            hub.model.field.focus(id);
                            cx.notify();
                        }
                    }))
                    .when_some(selected, |el, view| {
                        let Some(tab) = field.tabs.iter().find(|tab| tab.id == view) else {
                            return el;
                        };
                        let Some(session) = session else { return el };
                        let layout = tab.replay.field_layout();
                        let locked = field.layout_locked(session);
                        let estimate = tab.replay.estimate.borrow();
                        let enabled = estimate.enabled;

                        let label = if enabled {
                            format!(
                                "{} · {}",
                                layout.label(),
                                estimate.issue.as_deref().unwrap_or("Estimated physics")
                            )
                        } else {
                            layout.label().to_owned()
                        };
                        let el = if locked {
                            el.child(
                                div()
                                    .text_color(p.muted)
                                    .max_w(ui_px(200.))
                                    .truncate()
                                    .child(label),
                            )
                        } else {
                            let supplied = field.supplies_field_objects(session);
                            el.child(popup_button(
                                GpuiButton::new(("session-field", view))
                                    .label(label)
                                    .tooltip("Session field")
                                    .child(icon("down", p.dim)),
                                Anchor::TopRight,
                                move |_| {
                                    use crate::scene::FieldLayout;
                                    [FieldLayout::Empty, FieldLayout::Skills, FieldLayout::Match]
                                        .into_iter()
                                        .map(|choice| {
                                            crate::shell::context_menus::toggle_command(
                                                choice.label(),
                                                choice == layout,
                                                Command::SetSessionLayout(session, choice),
                                            )
                                        })
                                        .chain([crate::shell::context_menus::toggle_command(
                                            "Estimate pieces and moving fixtures with physics",
                                            enabled,
                                            Command::EstimateField(session, !enabled),
                                        )
                                        .enabled(
                                            layout != FieldLayout::Empty && (enabled || !supplied),
                                        )])
                                        .collect()
                                },
                                p,
                                cx,
                            ))
                        };
                        el.children(self.session_recording_button(view, p, cx))
                    })
                    .child(self.source_button(
                        if side == 0 { "add" } else { "add-second" },
                        width >= 820.,
                        p,
                        cx,
                    ))
                    .child(popup_button(
                        GpuiButton::new(("layout", side))
                            .tooltip("Session layout")
                            .child(icon("split", p.muted)),
                        Anchor::TopRight,
                        Self::layout_menu_items,
                        p,
                        cx,
                    )),
            ),
        )
    }
}
