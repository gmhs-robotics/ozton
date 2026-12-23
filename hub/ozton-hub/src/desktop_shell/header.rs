use super::{navigator::button, *};
impl Hub {
    pub(super) fn workspace(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let m = &mut self.model;
        let layout = crate::theme::responsive_layout(w.viewport_size().width.into());
        let launch = m.project.is_none() && matches!(m.page, Page::Robot | Page::Deploy);
        let scene = !launch && matches!(m.page, Page::Field | Page::Robot);
        let sidebar = if layout.inspector_overlay {
            m.field.show_inspector_drawer
        } else {
            layout.show_inspector && !m.field.hide_sidebar
        };
        let page = m.page;
        let mut root = div().size_full().relative().flex().flex_col();
        if launch {
            root = root.child(self.launch(p, w, cx));
        } else {
            root = root.child(self.bar(p, !layout.workspace_tabs, cx));
            let mut center = div().relative().flex().flex_1().min_h_0().min_w_0();
            if layout.workspace_tabs {
                center = center.child(self.navigator(p, cx));
            }
            if scene {
                let mut stage = div().flex_1().flex().flex_col().min_h_0().min_w_0();
                if page == Page::Field {
                    stage = stage.child(self.sessions(p, cx));
                }
                center = center.child(stage.child(self.viewports(p, w, cx)));
            }
            if !scene || sidebar {
                let mut fields = Form::new(page.label(), p, &mut self.fields, w, cx);
                self.model.page_form(&mut fields);
                let fields = fields.finish();
                let mut inspector = div()
                    .flex()
                    .flex_col()
                    .min_h_0()
                    .min_w_0()
                    .when_else(
                        scene,
                        |el| {
                            el.w(px(if page == Page::Robot { 360. } else { 288. }))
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
                    inspector = inspector.child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .pl_4()
                            .pr_2()
                            .flex_none()
                            .h(px(44.))
                            .border_b_1()
                            .border_color(p.border)
                            .child(icon("side", p.dim))
                            .child("Inspector")
                            .child(div().flex_1())
                            .child(button("hide", "close", "", p, cx, Self::toggle_inspector)),
                    );
                }
                center = center.child(
                    inspector
                        .child(
                            div()
                                .id(("page", page as usize))
                                .flex_1()
                                .min_h_0()
                                .overflow_y_scroll()
                                .p_3()
                                .child(fields),
                        )
                        .when(scene && page == Page::Field, |el| {
                            el.child(self.field_inspector_footer(p, cx))
                        }),
                );
            }
            root = root.child(center);
        }
        let mut terminal = Form::new("terminal", p, &mut self.fields, w, cx);
        self.model.terminal_ui(&mut terminal);
        if self.model.terminal.open {
            root = root.child(
                div()
                    .id("terminal")
                    .h(px(220.))
                    .flex_none()
                    .overflow_y_scroll()
                    .p_3()
                    .bg(p.panel)
                    .when(self.model.terminal.floating, |el| {
                        el.absolute()
                            .left_6()
                            .right_6()
                            .bottom_8()
                            .h(relative(0.55))
                            .occlude()
                            .border_1()
                            .border_color(p.border)
                    })
                    .child(terminal.finish()),
            );
        }
        if !launch || self.model.feedback.latest().is_some() {
            root = root.child(self.status(p, cx));
        }
        if self.model.modal_open() || self.menu.is_some() {
            root = root.child(self.dialog(p, w, cx));
        }
        root
    }
    fn field_inspector_footer(&self, p: Palette, cx: &Context<Self>) -> Div {
        use brain_overlay::BrainDock;
        let dock = self.brain.dock;
        let pill = |id: &'static str, label: &'static str, active: bool, target: BrainDock| {
            div()
                .id(id)
                .flex_1()
                .flex()
                .items_center()
                .justify_center()
                .h(px(24.))
                .rounded(px(4.))
                .cursor_pointer()
                .text_size(px(11.))
                .font_weight(if active {
                    FontWeight::SEMIBOLD
                } else {
                    FontWeight::MEDIUM
                })
                .bg(if active { p.raised } else { rgba(0x00000000) })
                .text_color(if active { p.accent } else { p.muted })
                .hover(move |s| s.bg(p.raised).text_color(p.text))
                .child(label)
                .on_click(cx.listener(move |hub, _, _, cx| {
                    hub.brain.dock = target;
                    cx.notify();
                }))
        };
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
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(
                        div()
                            .text_size(px(11.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.dim)
                            .child("V5 Brain"),
                    )
                    .child(
                        div()
                            .flex_1()
                            .flex()
                            .gap_0p5()
                            .p_0p5()
                            .rounded_md()
                            .border_1()
                            .border_color(p.border)
                            .bg(p.bg)
                            .child(pill("br-corner", "Corner", dock == BrainDock::Corner, BrainDock::Corner))
                            .child(pill("br-pop", "Pop out", dock == BrainDock::PopOut, BrainDock::PopOut))
                            .child(pill("br-hide", "Hide", dock == BrainDock::Hidden, BrainDock::Hidden)),
                    ),
            )
            .child(
                div()
                    .id("open-tech-inspector")
                    .flex()
                    .items_center()
                    .justify_center()
                    .gap_2()
                    .h(px(30.))
                    .rounded_md()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.raised)
                    .cursor_pointer()
                    .text_size(px(12.))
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
        let state = if let Some((label, progress)) = m.recordings.progress() {
            progress.map_or_else(
                || label.to_owned(),
                |f| format!("{label} · {:.0}%", f * 100.),
            )
        } else if let Some(task) = m.deployment.progress() {
            task.into()
        } else if m.page == Page::Robot && m.preview_geometry.robot_loading() {
            "Loading CAD…".into()
        } else if let Some(tab) = m
            .field
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == m.field.active && m.page == Page::Field)
        {
            if tab.geometry.robot_loading() {
                "Loading CAD…".into()
            } else if tab.replay.is_playing() {
                "Playing".into()
            } else if matches!(tab.source, Source::Replay { .. }) {
                "Replay paused".into()
            } else {
                tab.title()
            }
        } else {
            m.page.help().into()
        };
        let (label, error) = m.feedback.latest().unwrap_or((&state, false));
        div()
            .h(px(26.))
            .flex_none()
            .border_t_1()
            .border_color(p.border)
            .flex()
            .items_center()
            .gap_2()
            .px_2()
            .text_size(px(12.))
            .text_color(p.muted)
            .child(
                button("term", "terminal", "Terminal", p, cx, |h| {
                    h.model.terminal.toggle()
                })
                .h(px(24.)),
            )
            .child(div().w_px().h(px(14.)).bg(p.border))
            .child(
                div()
                    .flex_1()
                    .truncate()
                    .text_color(if error { p.red } else { p.muted })
                    .child(label.to_owned()),
            )
            .when(m.has_changes(), |el| el.child("Unsaved changes"))
            .child(
                button("journal", "pulse", "Diagnostics", p, cx, |h| {
                    h.menu = Some(Menu::Diagnostics)
                })
                .h(px(24.)),
            )
    }
}
