use gpui_component::{button::Button as KitButton, separator::Separator, status_bar::StatusBar};

use super::{
    commands::{BehaviorCommand, Command},
    navigator::button,
    *,
};
use crate::{
    app::{commands::Action, keybindings::ShortcutAction},
    theme::ui_px,
    ui::{rail, shortcut_hint, Button, ButtonSize},
    workspaces::robot::RobotSection,
};

fn format_playhead(secs: f64) -> String {
    let cs = (secs.max(0.0) * 100.).round() as u64;
    format!("{:02}:{:02}.{:02}", cs / 6000, cs / 100 % 60, cs % 100)
}

const FIELD_RAIL_ITEMS: [rail::RailItem; 4] = [
    rail::RailItem::new("sim", "Control & Pose"),
    rail::RailItem::new("layers", "Display & Overlays"),
    rail::RailItem::new("pulse", "Telemetry & Motion"),
    rail::RailItem::new("list", "Events, Logs & Diagnostics"),
];

const FIELD_RAIL_TITLES: [&str; 4] = [
    "Control & Pose",
    "Display & Overlays",
    "Telemetry & Motion",
    "Events & Diagnostics",
];

impl Hub {
    pub(crate) fn workspace(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let m = &mut self.model;
        let vw = f32::from(w.viewport_size().width);
        let layout = crate::theme::responsive_layout(vw / m.prefs.ui_scale());
        let launch =
            m.project.is_none() && matches!(m.page, Page::Robot | Page::Deploy | Page::Behaviors);
        let scene = !launch && matches!(m.page, Page::Field | Page::Robot);
        self.panels = resize::Panels::resolve(
            vw / m.prefs.ui_scale(),
            &m.prefs,
            m.page == Page::Robot,
            scene,
            m.field.inspector_open,
        );
        let sidebar = self.panels.inspector_visible;
        let page = m.page;
        let rule_open = self.rules.visible(m);
        let mut root = div().size_full().relative().flex().flex_col();
        if launch {
            root = root.child(self.launch(p, w, cx));
        } else {
            root = root.child(self.bar(p, !layout.workspace_tabs, w, cx));
            let mut center = div().relative().flex().flex_1().min_h_0().min_w_0();
            if layout.workspace_tabs {
                center = center.child(self.navigator(p, cx)).child(self.v_splitter(
                    "nav-resize",
                    resize::PanelTarget::Navigator,
                    p,
                    cx,
                ));
            }
            if scene {
                let mut stage = div().flex_1().flex().flex_col().min_h_0().min_w_0();
                if page == Page::Field {
                    let width = vw / self.model.prefs.ui_scale()
                        - self.panels.nav
                        - if sidebar && !layout.inspector_overlay {
                            self.panels.inspector
                        } else {
                            0.
                        };
                    stage = stage.child(self.sessions(width, p, cx));
                }
                center = center.child(stage.child(self.viewports(p, w, cx)));
            }
            if page == Page::Behaviors {
                center = center.child(self.behavior_workspace(p, w, cx));
            } else if !scene || sidebar {
                let page_body = match page {
                    _ if rule_open => self.rules.panel(p, cx).into_any_element(),
                    Page::Deploy => self.deploy_view(p, w, cx).into_any_element(),
                    Page::Devices => self.devices_view(p, w, cx).into_any_element(),
                    _ => {
                        let mut fields = Form::new(page.label(), p, &mut self.fields, w, cx);
                        self.model.page_form(&mut fields);
                        fields.finish().into_any_element()
                    }
                };
                let robot = page == Page::Robot;
                let mut inspector = div()
                    .flex()
                    .flex_row()
                    .min_h_0()
                    .min_w_0()
                    .when_else(
                        scene,
                        |el| {
                            el.w(ui_px(self.panels.inspector))
                                .flex_none()
                                .bg(p.panel)
                                .border_l_1()
                                .border_color(p.border)
                        },
                        |el| el.flex_1(),
                    )
                    .when(scene && layout.inspector_overlay, |el| {
                        el.absolute().right_0().top_0().bottom_0().occlude()
                    });

                if scene {
                    let side_rail = if robot {
                        let has_unwired = self.model.sim_config.unwired_component_count() > 0;
                        let has_tags = self
                            .model
                            .project
                            .as_ref()
                            .is_some_and(|proj| !proj.all_robot_tags().is_empty());
                        let items = RobotSection::rail_items(has_unwired, has_tags, p);
                        rail::vertical_rail(
                            "robot-rail",
                            &items,
                            self.model.robot_ui.section.index(),
                            p,
                            cx,
                            |hub, idx, w, cx| {
                                hub.focus.focus(w, cx);
                                hub.model
                                    .robot_ui
                                    .set_section(RobotSection::from_index(idx));
                                hub.rules.close();
                                if let Some(view) = hub.views.get_mut(&0) {
                                    view.dirty = true;
                                }
                            },
                        )
                    } else {
                        rail::vertical_rail(
                            "field-rail",
                            &FIELD_RAIL_ITEMS,
                            self.model.field.inspector_tab,
                            p,
                            cx,
                            |hub, idx, w, cx| {
                                hub.focus.focus(w, cx);
                                hub.rules.close();
                                hub.model.field.select_inspector(idx);
                            },
                        )
                    };
                    inspector = inspector.child(side_rail);
                }

                let mut body_col = div().flex().flex_col().flex_1().min_h_0().min_w_0();
                if scene {
                    let section_title = if rule_open {
                        "Game manual"
                    } else if robot {
                        self.model.robot_ui.section.title()
                    } else if self.model.field.comparing_poses() {
                        "Compare poses"
                    } else if self.model.field.inspector_tab == 0
                        && self.model.field.tabs.iter().any(|tab| {
                            Some(tab.id) == self.model.field.active
                                && matches!(tab.source, Source::Simulation(_))
                        })
                    {
                        "Field control"
                    } else {
                        FIELD_RAIL_TITLES
                            .get(self.model.field.inspector_tab)
                            .copied()
                            .unwrap_or("Inspector")
                    };
                    body_col = body_col.child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .pl_3()
                            .pr_2()
                            .flex_none()
                            .h(ui_px(38.))
                            .when(rule_open, |el| {
                                el.child(
                                    button(
                                        "back-to-inspector",
                                        "back",
                                        "",
                                        p,
                                        cx,
                                        Command::CloseRulebook,
                                    )
                                    .accessibility_label("Back to controls"),
                                )
                            })
                            .border_b_1()
                            .border_color(p.border)
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .text_color(p.text)
                                    .truncate()
                                    .child(section_title),
                            )
                            .child(div().flex_1())
                            .child(
                                button("hide", "close", "", p, cx, Command::ToggleInspector)
                                    .accessibility_label("Hide inspector")
                                    .tooltip("Hide inspector"),
                            ),
                    );
                }

                body_col = body_col
                    .child(
                        div()
                            .id(if rule_open {
                                ElementId::Name(self.rules.scroll_key())
                            } else {
                                ("page", page as usize).into()
                            })
                            .flex_1()
                            .min_h_0()
                            .overflow_y_scroll()
                            .p_3()
                            .child(page_body),
                    )
                    .when(scene && robot && !rule_open, |el| {
                        el.child(self.robot_inspector_footer(p, cx))
                    });

                inspector = inspector.child(body_col);

                if scene && !layout.inspector_overlay {
                    center = center.child(self.v_splitter(
                        "inspector-resize",
                        resize::PanelTarget::Inspector { robot },
                        p,
                        cx,
                    ));
                }
                center = center.child(inspector);
            }
            root = root.child(center);
        }
        self.model.sync_terminal();
        self.terminal_view.sync_project(self.model.root(), cx);
        if self.model.terminal.open {
            root = root.child(self.terminal_panel(p, w, cx));
        } else {
            self.terminal_view.mark_closed(w, &self.focus, cx);
        }
        if !launch || self.model.feedback.latest().is_some() {
            root = root.child(self.status(p, cx));
        }
        self.with_overlays(root, p, w, cx)
    }

    fn robot_inspector_footer(&self, p: Palette, cx: &Context<Self>) -> Div {
        let dirty = self.model.robot_has_unsaved_changes();
        let blocked = self.model.deployment.busy()
            || self.model.sim_config.importing()
            || self.model.description.editing_device();
        let can_save = dirty && !blocked;
        div()
            .flex()
            .items_center()
            .gap_2()
            .px_3()
            .py_2()
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(
                Button::Primary
                    .component("robot-save-btn", can_save, p)
                    .flex_1()
                    .when(can_save, |el| {
                        el.on_click(cx.listener(|hub, _, w, cx| {
                            hub.focus.focus(w, cx);
                            hub.dispatch(Command::SaveRobot, w, cx);
                        }))
                    })
                    .child(if dirty { "Save changes" } else { "Saved" }),
            )
            .child(
                Button::Secondary
                    .component("robot-reload-btn", !blocked, p)
                    .when(!blocked, |el| {
                        el.on_click(cx.listener(|hub, _, w, cx| {
                            hub.focus.focus(w, cx);
                            hub.dispatch(Command::ReloadRobot, w, cx);
                        }))
                    })
                    .child("Reload"),
            )
    }

    fn status(&self, p: Palette, cx: &Context<Self>) -> Div {
        let m = &self.model;
        // An open terminal already shows build progress and cancellation.
        let active_task = m
            .active_task()
            .filter(|task| !(m.terminal.open && task.terminal_job && task.cancellable));
        let (feedback_text, feedback_error) = m
            .feedback
            .latest()
            .map_or((m.page.help(), false), |(msg, err)| (msg, err));
        let unread_errors = m.terminal.unread_errors();
        let term_open = m.terminal.open;

        let kind = if term_open {
            Button::Selected
        } else {
            Button::Quiet
        };
        let mut term_item = kind
            .component_sized("term", ButtonSize::Xs, true, p)
            .compact()
            .accessibility_label("Terminal")
            .child(icons::icon_sized(
                "terminal",
                if term_open { p.accent } else { p.muted },
                13.,
            ))
            .child("Terminal")
            .tooltip(shortcut_hint(
                "Toggle terminal",
                m.prefs
                    .keybindings
                    .display_for(ShortcutAction::ToggleTerminal),
            ));
        if unread_errors > 0 {
            term_item = term_item.child(
                div()
                    .text_size(ui_px(11.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.red)
                    .child(format!("· {unread_errors} err")),
            );
        }
        let term_bar = term_item
            .child(icons::icon_sized(
                if term_open { "down" } else { "chevron_up" },
                p.dim,
                12.,
            ))
            .on_click(cx.listener(|hub, _, window, cx| {
                hub.focus.focus(window, cx);
                hub.menu = None;
                hub.dispatch(Command::ToggleTerminal, window, cx);
            }));

        let center_el: AnyElement = if let Some(task) = &active_task {
            let sim_tab = task.sim_tab;
            let cancellable = task.cancellable;
            let terminal_job = task.terminal_job;
            div()
                .flex()
                .items_center()
                .gap_2()
                .min_w_0()
                .child(
                    div()
                        .id("status-task-label")
                        .max_w(ui_px(260.))
                        .truncate()
                        .text_color(p.accent)
                        .when(terminal_job, |el| {
                            el.cursor_pointer()
                                .on_click(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::RevealTerminal, window, cx);
                                }))
                        })
                        .child(task.label.clone()),
                )
                .child(
                    div()
                        .w(ui_px(120.))
                        .flex_none()
                        .child(feedback_ui::progress_bar(task.fraction, p, p.raised, 4.)),
                )
                .when(cancellable, |el| {
                    el.child(
                        status_button("status-task-cancel", p)
                            .accessibility_label("Cancel active operation")
                            .child(icons::icon_sized("stop", p.red, 13.))
                            .child("Cancel")
                            .text_color(p.red)
                            .tooltip("Cancel active operation")
                            .on_click(cx.listener(move |hub, _, window, cx| {
                                hub.dispatch(Command::CancelBuild(sim_tab), window, cx);
                            })),
                    )
                })
                .into_any_element()
        } else {
            div()
                .min_w_0()
                .truncate()
                .text_color(if feedback_error { p.red } else { p.muted })
                .child(feedback_text.to_owned())
                .into_any_element()
        };

        let mut right_items: Vec<AnyElement> = Vec::new();
        let push_right = |items: &mut Vec<AnyElement>, el: AnyElement| {
            if !items.is_empty() {
                items.push(Separator::vertical().h(ui_px(14.)).into_any_element());
            }
            items.push(el);
        };

        if m.has_changes() {
            push_right(
                &mut right_items,
                status_button("status-unsaved", p)
                    .accessibility_label("Save changes")
                    .child(icons::icon_sized("edit", p.yellow, 13.))
                    .child("Modified")
                    .text_color(p.yellow)
                    .tooltip(shortcut_hint(
                        "Save changes",
                        m.prefs.keybindings.display_for(ShortcutAction::SaveChanges),
                    ))
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.dispatch(Command::Action(Action::Save), window, cx);
                    }))
                    .into_any_element(),
            );
        }

        match m.page {
            Page::Field => {
                if let Some(tab) = m
                    .field
                    .tabs
                    .iter()
                    .find(|tab| Some(tab.id) == m.field.active)
                {
                    let context_text = match &tab.source {
                        Source::Replay { .. } => {
                            let state = if tab.replay.is_playing() {
                                "Playing"
                            } else {
                                "Paused"
                            };
                            format!("{state} · {}", format_playhead(tab.replay.t))
                        }
                        Source::Simulation(sim) => {
                            if sim.running() {
                                let t = sim.status().map_or(tab.replay.t, |s| s.time_s);
                                format!("Sim · {}", format_playhead(t))
                            } else {
                                "Sim · Idle".to_owned()
                            }
                        }
                        Source::Usb(_) => {
                            if tab.source.streaming() {
                                format!("USB · {}", format_playhead(tab.replay.t))
                            } else {
                                "USB".to_owned()
                            }
                        }
                        Source::Camera(_) => "Camera".to_owned(),
                    };
                    push_right(
                        &mut right_items,
                        div()
                            .px_1()
                            .font_family(crate::theme::mono_font())
                            .text_size(ui_px(11.))
                            .text_color(p.muted)
                            .child(context_text)
                            .into_any_element(),
                    );
                }
            }
            Page::Behaviors => {
                let zoom_pct = (m.behaviors.view.zoom * 100.).round() as i32;
                push_right(
                    &mut right_items,
                    status_button("status-behavior-zoom", p)
                        .label(format!("{zoom_pct}%"))
                        .accessibility_label("Fit behavior graph")
                        .tooltip(shortcut_hint(
                            "Fit behavior graph",
                            m.prefs.keybindings.display_for(ShortcutAction::FitView),
                        ))
                        .font_family(crate::theme::mono_font())
                        .on_click(cx.listener(|hub, _, window, cx| {
                            hub.focus.focus(window, cx);
                            hub.dispatch(Command::Behavior(BehaviorCommand::Fit), window, cx);
                        }))
                        .into_any_element(),
                );
            }
            _ => {}
        }

        let scale = m.prefs.ui_scale();
        if (scale - 1.0).abs() > 0.005 {
            let scale_pct = (scale * 100.).round() as i32;
            push_right(
                &mut right_items,
                status_button("status-ui-scale", p)
                    .label(format!("{scale_pct}%"))
                    .accessibility_label("Reset UI scale to 100%")
                    .tooltip("Reset UI scale to 100%")
                    .font_family(crate::theme::mono_font())
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.dispatch(Command::ResetScale, window, cx);
                    }))
                    .into_any_element(),
            );
        }

        let bar = right_items.into_iter().fold(
            StatusBar::new()
                .h(ui_px(26.))
                .py_0()
                .bg(p.panel)
                .border_color(p.border)
                .text_size(ui_px(11.5))
                .text_color(p.muted)
                .left(term_bar)
                .left(Separator::vertical().h(ui_px(14.)))
                .child(center_el),
            |bar, item| bar.right(item),
        );

        div()
            .flex()
            .flex_col()
            .flex_none()
            .when(!term_open, |el| {
                el.child(self.h_splitter("status-pull-up", resize::PanelTarget::Terminal, p, cx))
            })
            .child(bar)
    }
}

fn status_button(id: &'static str, p: Palette) -> KitButton {
    Button::Quiet
        .component_sized(id, ButtonSize::Xs, true, p)
        .compact()
}
