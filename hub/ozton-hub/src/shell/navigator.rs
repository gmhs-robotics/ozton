//! Commands and navigation shared by the expanded and compact workspaces.
// GPUI Base uses this wrapper to reveal custom controls during focus traversal.
use gpui_base::A11yDisabledExt as _;
use gpui_component::{button::Button, scroll::ScrollableElement as _, tooltip::Tooltip};

use super::{commands::Command, popup_menus::popup_button, *};
use crate::{
    app::{commands::Action, keybindings::ShortcutAction},
    theme::ui_px,
    ui::{self as controls, shortcut_hint},
    workspaces::robot::RobotSection,
};

pub(crate) fn button(
    id: impl Into<ElementId>,
    glyph: &str,
    label: impl Into<String>,
    p: Palette,
    cx: &Context<Hub>,
    command: Command,
) -> gpui_component::button::Button {
    let label = label.into();
    controls::Button::Quiet
        .component(id, true, p)
        .when(label.is_empty(), |el| el.w(ui_px(32.)).px_0())
        .child(icon(glyph, p.muted))
        .when(!label.is_empty(), |el| el.child(label))
        .on_click(cx.listener(move |hub, _, window, cx| {
            hub.focus.focus(window, cx);
            hub.dispatch(command.clone(), window, cx);
        }))
}
fn source_label(
    session: u64,
    tab: &crate::workspaces::field::Tab,
    max_width: f32,
    show_tooltip: bool,
) -> Stateful<Div> {
    let (title, filename) = if let Some(path) = tab.recording_path() {
        (
            crate::workspaces::runs::recording_display_name(path, None).0,
            path.display().to_string(),
        )
    } else {
        (
            format!("Session {} · {}", session, tab.display_title()),
            tab.title(),
        )
    };
    div()
        .id(("source-label", tab.id))
        .min_w_0()
        .max_w(ui_px(max_width))
        .truncate()
        .child(title)
        .when(show_tooltip, |el| {
            el.tooltip(move |w, cx| Tooltip::new(filename.clone()).build(w, cx))
        })
}

pub(crate) fn source_glyph(source: &Source) -> &'static str {
    match source {
        Source::Shared { .. } => "field",
        Source::Usb(_) => "usb",
        Source::Replay { .. } => "record",
        Source::Simulation(_) => "sim",
        Source::Camera(_) => "camera",
    }
}
fn caption(label: &'static str, p: Palette) -> Div {
    div()
        .h(ui_px(40.))
        .px_4()
        .flex()
        .items_center()
        .text_size(ui_px(11.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(p.dim)
        .child(label)
}
impl Hub {
    pub(crate) fn bar(&self, p: Palette, compact: bool, w: &Window, cx: &Context<Self>) -> Div {
        let name = self
            .model
            .project
            .as_ref()
            .map_or("Project", |project| project.name.as_str());
        let controls = self.window_controls_layout(w, cx);
        let left_controls =
            self.render_window_controls("window-controls-left", &controls.left, true, p, w, cx);
        let right_controls =
            self.render_window_controls("window-controls-right", &controls.right, false, p, w, cx);
        let left_inset = super::titlebar::native_controls_inset(w);
        let scale = self.model.prefs.ui_scale();
        let available = f32::from(w.viewport_size().width - left_inset) / scale
            - 40. * (controls.left.len() + controls.right.len()) as f32;
        let condensed = available < 860.;
        let minimal = available < 540.;
        let unread_errors = self.model.terminal.unread_errors();
        let terminal_label: SharedString = if unread_errors == 0 {
            "Toggle terminal".into()
        } else {
            format!("Toggle terminal ({unread_errors} unread errors)").into()
        };
        let has_left = left_controls.is_some();
        let has_right = right_controls.is_some();
        let radii = gpui_component::window_corner_radii(w, cx);
        let middle = div()
            .flex()
            .flex_1()
            .min_w_0()
            .overflow_hidden()
            .items_center()
            .gap_1()
            .h_full()
            .when(compact, |el| {
                el.child(popup_button(
                    Button::new("menu")
                        .child(icon("menu", p.text))
                        .tooltip("Navigate"),
                    Anchor::TopLeft,
                    Self::navigation_menu_items,
                    p,
                    cx,
                ))
            })
            .when(!condensed, |el| {
                el.child(
                    self.titlebar_drag_region("titlebar-brand-drag", w, cx)
                        .flex()
                        .flex_none()
                        .items_center()
                        .h_full()
                        .gap_2()
                        .px_1()
                        .child(brand(p.is_light, 20.)),
                )
                .child(div().mx_2().h(ui_px(20.)).w_px().bg(p.border))
            })
            .child(popup_button(
                Button::new("project")
                    .tooltip(
                        self.model
                            .root()
                            .map_or_else(|| name.to_owned(), |root| root.display().to_string()),
                    )
                    .child(icon("folder", p.muted))
                    .when(!minimal, |el| {
                        el.child(
                            div()
                                .max_w(ui_px(if available < 710. { 88. } else { 176. }))
                                .truncate()
                                .child(name.to_owned()),
                        )
                        .child(icon("down", p.dim))
                    }),
                Anchor::TopLeft,
                Self::project_menu_items,
                p,
                cx,
            ))
            .when(self.model.has_changes(), |el| {
                el.child(
                    button(
                        "save-project",
                        "edit",
                        if condensed { "" } else { "Save" },
                        p,
                        cx,
                        Command::Action(Action::Save),
                    )
                    .flex_none()
                    .accessibility_label("Save project")
                    .tooltip(shortcut_hint(
                        "Save project",
                        self.model
                            .prefs
                            .keybindings
                            .display_for(ShortcutAction::SaveChanges),
                    )),
                )
            })
            .child(
                self.titlebar_drag_region("titlebar-drag", w, cx)
                    .flex_1()
                    .h_full()
                    .min_w(ui_px(16.)),
            )
            .child(
                button(
                    "quick",
                    "search",
                    if available < 1140. {
                        ""
                    } else {
                        "Quick Actions"
                    },
                    p,
                    cx,
                    Command::QuickActions,
                )
                .when(available >= 1140. && !self.settings.open, |el| {
                    el.children(
                        self.navigation_prompts(p)
                            .map(|g| g.glyph(crate::app::controller::PadButton::North)),
                    )
                })
                .accessibility_label("Quick Actions")
                .tooltip(shortcut_hint(
                    "Quick Actions",
                    self.model
                        .prefs
                        .keybindings
                        .display_for(ShortcutAction::QuickActions),
                )),
            )
            .when(!minimal, |el| {
                el.child(self.device_bar(p, available < 1180., cx)).child(
                    button("output", "terminal", "", p, cx, Command::ToggleTerminal)
                        .relative()
                        .accessibility_label(terminal_label.clone())
                        .when(unread_errors > 0, |el| {
                            el.child(
                                div()
                                    .absolute()
                                    .top(ui_px(5.))
                                    .right(ui_px(5.))
                                    .size(ui_px(6.))
                                    .rounded_full()
                                    .bg(p.red),
                            )
                        })
                        .tooltip(shortcut_hint(
                            terminal_label,
                            self.model
                                .prefs
                                .keybindings
                                .display_for(ShortcutAction::ToggleTerminal),
                        )),
                )
            })
            .when(self.model.project.is_some() && !self.settings.open, |el| {
                el.child(
                    button(
                        "robot-devices",
                        "smart-port",
                        "",
                        p,
                        cx,
                        Command::OpenRobotSection(RobotSection::Devices),
                    )
                    .accessibility_label("Configure robot devices")
                    .tooltip("Configure robot devices"),
                )
            })
            .when(self.model.page == Page::Field, |el| {
                el.child(
                    button("toggle", "side", "", p, cx, Command::ToggleInspector)
                        .accessibility_label("Toggle inspector")
                        .tooltip("Toggle inspector"),
                )
            })
            .when(!minimal, |el| {
                el.child(self.deploy_bar(p, available < 1050., cx))
            });
        div()
            .flex()
            .h(ui_px(48.))
            .flex_none()
            .when(left_inset > px(0.), |el| el.pl(left_inset))
            .when(left_inset == px(0.) && !has_left, |el| el.pl_3())
            .when(!has_right, |el| el.pr_3())
            .gap_1()
            .items_center()
            .rounded_tl(radii.top_left)
            .rounded_tr(radii.top_right)
            .border_b_1()
            .border_color(p.border)
            .when_some(left_controls, |el, group| {
                el.child(group).child(div().w_1())
            })
            .child(middle)
            .when_some(right_controls, |el, group| {
                el.child(div().mx_1().h(ui_px(20.)).w_px().bg(p.border))
                    .child(group)
            })
    }
    pub(crate) fn toggle_inspector(&mut self) {
        self.rules.close();
        self.model.field.inspector_open = Some(!self.panels.inspector_visible);
    }
    pub(crate) fn navigator(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let mut body = div()
            .overflow_y_scrollbar()
            .id("navigator-scroll")
            .flex_1()
            .min_h_0()
            .pt_1()
            .child(
                caption("Workspace", p)
                    .justify_between()
                    .children(self.tab_prompts(p)),
            );
        for (page, glyph) in Page::ALL
            .into_iter()
            .zip(["robot", "field", "nodes", "pulse", "record", "usb", "chip"])
        {
            if page == Page::Recordings && !Command::Navigate(page).enabled(self) {
                continue;
            }
            let selected = page == self.model.page;
            body = body.child(
                div()
                    .id(page.label())
                    .map(|el| controls::interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(selected)
                    .flex()
                    .items_center()
                    .h(ui_px(36.))
                    .gap_3()
                    .pl(ui_px(17.))
                    .border_l(px(3.))
                    .border_color(if selected { p.accent } else { p.panel })
                    .when(selected, |el| {
                        el.bg(p.raised).font_weight(FontWeight::SEMIBOLD)
                    })
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(glyph, if selected { p.accent } else { p.dim }))
                    .child(page.label())
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.focus.focus(w, cx);
                        hub.dispatch(Command::Navigate(page), w, cx);
                    }))
                    .a11y_disabled(false),
            );
        }
        body = body.child(div().h_px().my_3().bg(p.border)).child(
            caption("Sessions", p).justify_between().child(
                button("new-session", "plus", "", p, cx, Command::StartLive).tooltip("New session"),
            ),
        );
        for (session, tab) in self.model.field.session_views() {
            let id = tab.id;
            let active = self.model.page == Page::Field
                && self
                    .model
                    .field
                    .active
                    .and_then(|view| self.model.field.session_id(view))
                    == Some(session);
            let recording = self
                .model
                .field
                .recording_status(id)
                .is_some_and(|(_, on, _)| on);
            body = body.child(
                div()
                    .id(("source", id))
                    .map(|el| controls::interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(active)
                    .mx_2()
                    .px_3()
                    .h(ui_px(36.))
                    .flex()
                    .gap_2()
                    .items_center()
                    .rounded_md()
                    .when(active, |el| el.bg(p.raised))
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(
                        source_glyph(&tab.source),
                        if active { p.accent } else { p.muted },
                    ))
                    .when(recording, |el| el.child(icon("record", p.red)))
                    .child(source_label(
                        session,
                        tab,
                        self.panels.nav,
                        self.context_menu.is_none(),
                    ))
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.focus.focus(w, cx);
                        hub.dispatch(Command::Overview(session), w, cx);
                    }))
                    .on_mouse_down(
                        MouseButton::Right,
                        cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                            cx.stop_propagation();
                            let items = vec![super::context_menus::danger(
                                "Close session",
                                Some("close"),
                                Command::CloseSession(session),
                            )];
                            hub.open_context_menu(e.position, items, w, cx);
                        }),
                    )
                    .a11y_disabled(false),
            );
        }

        let settings_open = self.settings.open;
        let has_error = self.model.feedback.has_error();
        let footer = div()
            .flex_none()
            .border_t_1()
            .border_color(p.border)
            .px_2()
            .py_1p5()
            .flex()
            .items_center()
            .gap_1()
            .child(
                controls::Button::Quiet
                    .component("sidebar-settings-btn", true, p)
                    .w(ui_px(32.))
                    .px_0()
                    .accessibility_label("Settings")
                    .relative()
                    .when(settings_open, |el| el.bg(p.raised))
                    .tooltip(shortcut_hint(
                        "Settings",
                        self.model
                            .prefs
                            .keybindings
                            .display_for(ShortcutAction::OpenSettings),
                    ))
                    .child(icon("gear", if settings_open { p.accent } else { p.muted }))
                    .when(has_error, |el| {
                        el.child(
                            div()
                                .absolute()
                                .top(ui_px(5.))
                                .right(ui_px(5.))
                                .size(ui_px(7.))
                                .rounded_full()
                                .bg(p.yellow)
                                .border_1()
                                .border_color(p.panel),
                        )
                    })
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.dispatch(Command::ToggleSettings, w, cx);
                    })),
            );

        div()
            .id("navigator")
            .flex_none()
            .flex()
            .flex_col()
            .h_full()
            .bg(p.panel)
            .w(ui_px(self.panels.nav))
            .border_r_1()
            .border_color(p.border)
            .child(body)
            .child(footer)
    }
}
