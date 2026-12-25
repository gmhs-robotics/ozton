use super::{navigator::button, rail, *};
use crate::{desktop_robot::RobotSection, theme::ui_px};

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
    pub(super) fn workspace(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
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
                    Page::Deploy => self.deploy_view(p, w, cx).into_any_element(),
                    Page::Runs => self.runs_view(p, w, cx).into_any_element(),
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
                                hub.model.field.select_inspector(idx);
                            },
                        )
                    };
                    inspector = inspector.child(side_rail);
                }

                let mut body_col = div().flex().flex_col().flex_1().min_h_0().min_w_0();
                if scene {
                    let section_title = if robot {
                        self.model.robot_ui.section.title()
                    } else if self.model.field.comparing_poses() {
                        "Compare poses"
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
                                button("hide", "close", "", p, cx, Self::toggle_inspector).tooltip(
                                    |w, cx| {
                                        gpui_component::tooltip::Tooltip::new("Hide inspector")
                                            .build(w, cx)
                                    },
                                ),
                            ),
                    );
                }

                body_col = body_col
                    .child(
                        div()
                            .id(("page", page as usize))
                            .flex_1()
                            .min_h_0()
                            .overflow_y_scroll()
                            .p_3()
                            .child(page_body),
                    )
                    .when(scene && robot, |el| {
                        el.child(self.robot_inspector_footer(p, cx))
                    })
                    .when(scene && page == Page::Field, |el| {
                        el.child(self.field_inspector_footer(p, cx))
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
        if self.model.terminal.open {
            root = root.child(self.terminal_panel(p, w, cx));
        } else {
            self.terminal_view.mark_closed();
        }
        if !launch || self.model.feedback.latest().is_some() {
            root = root.child(self.status(p, cx));
        }
        if self.model.v5.popover_open {
            root = root.child(self.device_popover(p, cx));
        }
        if self.model.command.is_some() {
            root = root.child(self.command_palette(p, w, cx));
        }
        if (self.model.modal_open() && self.model.command.is_none()) || self.menu.is_some() {
            root = root.child(self.dialog(p, w, cx));
        }
        if let Some(modal) = self.settings_modal(p, w, cx) {
            root = root.child(modal);
        }
        if let Some(dialog) = self.appearance_dialog(p, w, cx) {
            root = root.child(dialog);
        }
        root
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
                div()
                    .id("robot-save-btn")
                    .flex_1()
                    .h(ui_px(30.))
                    .flex()
                    .items_center()
                    .justify_center()
                    .gap_1p5()
                    .rounded_md()
                    .border_1()
                    .bg(if can_save { p.accent } else { p.raised })
                    .border_color(if can_save { p.accent } else { p.border })
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(if can_save { p.on_action } else { p.dim })
                    .when(!can_save, |el| el.opacity(0.6))
                    .when(can_save, |el| {
                        el.cursor_pointer()
                            .hover(move |s| s.border_color(p.outline))
                            .on_click(cx.listener(|hub, _, w, cx| {
                                hub.focus.focus(w, cx);
                                hub.model.save_robot_changes();
                                if let Some(view) = hub.views.get_mut(&0) {
                                    view.dirty = true;
                                }
                                cx.notify();
                            }))
                    })
                    .child(if dirty { "Save changes" } else { "Saved" }),
            )
            .child(
                div()
                    .id("robot-reload-btn")
                    .px_2p5()
                    .h(ui_px(30.))
                    .flex()
                    .items_center()
                    .justify_center()
                    .rounded_md()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.raised)
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.text)
                    .when(blocked, |el| el.opacity(0.5))
                    .when(!blocked, |el| {
                        el.cursor_pointer()
                            .hover(move |s| s.border_color(p.outline))
                            .on_click(cx.listener(|hub, _, w, cx| {
                                hub.focus.focus(w, cx);
                                hub.model.reload_robot_changes();
                                if let Some(view) = hub.views.get_mut(&0) {
                                    view.dirty = true;
                                }
                                cx.notify();
                            }))
                    })
                    .child("Reload"),
            )
    }

    fn field_inspector_footer(&self, p: Palette, cx: &Context<Self>) -> Div {
        div()
            .flex()
            .flex_col()
            .gap_2()
            .p_3()
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(
                div()
                    .id("open-tech-inspector")
                    .flex()
                    .items_center()
                    .justify_center()
                    .gap_2()
                    .h(ui_px(30.))
                    .rounded_md()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.raised)
                    .cursor_pointer()
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.text)
                    .hover(move |s| s.border_color(p.outline))
                    .child(icon("info", p.accent))
                    .child("Full Robot Inspector…")
                    .on_click(cx.listener(|hub, _, _, cx| {
                        hub.open_tech_inspector(cx);
                    })),
            )
    }
    fn status(&self, p: Palette, cx: &Context<Self>) -> Div {
        let m = &self.model;
        // An open terminal already shows build progress and cancellation.
        let active_task = m
            .active_task()
            .filter(|task| !(m.terminal.open && task.terminal_job && task.cancellable));
        let fallback_state = if let Some(tab) = m
            .field
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == m.field.active && m.page == Page::Field)
        {
            if tab.replay.is_playing() {
                "Playing".into()
            } else if matches!(tab.source, Source::Replay { .. }) {
                "Replay paused".into()
            } else {
                tab.title()
            }
        } else {
            m.page.help().into()
        };
        let (label, error) = if let Some(task) = &active_task {
            (task.label.as_str(), false)
        } else {
            m.feedback.latest().unwrap_or((&fallback_state, false))
        };
        let unread_errors = m.terminal.unread_errors();
        let term_open = m.terminal.open;
        let term_bar = button("term", "terminal", "Terminal", p, cx, |h| {
            h.model.terminal.toggle()
        })
        .h(ui_px(32.))
        .when(term_open, |el| el.bg(p.raised).text_color(p.text))
        .when(unread_errors > 0, |el| {
            el.child(
                div()
                    .px_1()
                    .rounded_sm()
                    .bg(rgba(0xE0414A28))
                    .text_size(ui_px(11.))
                    .text_color(p.red)
                    .child(format!("{unread_errors} err")),
            )
        })
        .child(icon(if term_open { "down" } else { "chevron_up" }, p.dim));
        let task_bar = active_task.as_ref().map(|task| {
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
                        .max_w(ui_px(280.))
                        .truncate()
                        .text_color(p.accent)
                        .when(terminal_job, |el| {
                            el.cursor_pointer().on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.terminal.reveal();
                                cx.notify();
                            }))
                        })
                        .child(task.label.clone()),
                )
                .child(
                    div()
                        .w(ui_px(136.))
                        .flex_none()
                        .child(feedback_ui::progress_bar(task.fraction, p, p.raised, 5.)),
                )
                .when(cancellable, |el| {
                    el.child(
                        div()
                            .id("status-task-cancel")
                            .flex()
                            .items_center()
                            .gap_1()
                            .h(ui_px(26.))
                            .px_2()
                            .rounded_md()
                            .cursor_pointer()
                            .text_size(ui_px(11.5))
                            .text_color(p.red)
                            .hover(move |s| s.bg(p.raised))
                            .child(icons::icon_sized("stop", p.red, 12.))
                            .child("Cancel")
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                hub.model.cancel_active_build(sim_tab);
                                cx.notify();
                            })),
                    )
                })
        });
        div()
            .flex()
            .flex_col()
            .flex_none()
            .when(!term_open, |el| {
                el.child(self.h_splitter("status-pull-up", resize::PanelTarget::Terminal, p, cx))
            })
            .child(
                div()
                    .h(ui_px(48.))
                    .flex_none()
                    .border_t_1()
                    .border_color(p.border)
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_3()
                    .text_size(ui_px(12.))
                    .text_color(p.muted)
                    .child(term_bar)
                    .child(div().mx_1().w_px().h(ui_px(20.)).bg(p.border))
                    .when_else(
                        task_bar.is_some(),
                        |el| el.children(task_bar).child(div().flex_1()),
                        |el| {
                            el.child(
                                div()
                                    .flex_1()
                                    .truncate()
                                    .text_color(if error { p.red } else { p.muted })
                                    .child(label.to_owned()),
                            )
                        },
                    )
                    .when(m.has_changes(), |el| {
                        el.child(
                            div()
                                .px_2()
                                .py_0p5()
                                .rounded_md()
                                .bg(p.raised)
                                .text_size(ui_px(11.))
                                .text_color(p.yellow)
                                .child("Unsaved changes"),
                        )
                    })
                    .child(
                        button("journal", "pulse", "Diagnostics", p, cx, |h| {
                            h.menu = Some(Menu::Diagnostics)
                        })
                        .h(ui_px(32.)),
                    ),
            )
    }
}
