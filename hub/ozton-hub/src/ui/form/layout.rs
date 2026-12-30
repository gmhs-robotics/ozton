use super::*;
use crate::theme::ui_px;
impl Form<'_, '_> {
    pub fn scope<R>(&mut self, key: impl Hash, body: impl FnOnce(&mut Self) -> R) -> R {
        let old = self.scope;
        self.scope = hash((old, key));
        let result = body(self);
        self.scope = old;
        result
    }
    pub fn enabled<R>(&mut self, enabled: bool, body: impl FnOnce(&mut Self) -> R) -> R {
        let old = self.enabled;
        self.enabled &= enabled;
        let result = body(self);
        self.enabled = old;
        result
    }
    pub(crate) fn container<R>(&mut self, node: Div, body: impl FnOnce(&mut Self) -> R) -> R {
        let old = std::mem::take(&mut self.nodes);
        let result = body(self);
        let children = std::mem::replace(&mut self.nodes, old);
        if !children.is_empty() {
            self.push(node.children(children));
        }
        result
    }
    pub fn item_list(&mut self, body: impl FnOnce(&mut Self)) {
        self.container(column().gap_0(), body);
    }
    pub fn readout(&mut self, label: &str, value: impl ToString) {
        self.push(
            div()
                .w_full()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(label.to_owned())
                .child(
                    div()
                        .text_color(self.p.muted)
                        .font_family(crate::theme::mono_font())
                        .child(value.to_string()),
                ),
        );
    }

    #[track_caller]
    pub fn item(&mut self, label: &str, value: &str, glyph: &'static str) -> bool {
        self.item_with_hover(label, value, glyph, |row| row)
    }

    #[track_caller]
    pub fn item_with_hover(
        &mut self,
        label: &str,
        value: &str,
        glyph: &'static str,
        hover: impl FnOnce(Stateful<Div>) -> Stateful<Div>,
    ) -> bool {
        let p = self.p;
        self.custom_action((label, value), |id, enabled| {
            let row = div()
                .id(id)
                .role(Role::Button)
                .aria_label(format!("{label} {value}"))
                .w_full()
                .min_h(ui_px(32.))
                .rounded_md()
                .flex()
                .items_center()
                .gap_2()
                .px_2()
                .child(crate::ui::icons::icon(glyph, p.muted))
                .child(div().flex_1().min_w_0().truncate().child(label.to_owned()))
                .child(
                    div()
                        .flex_none()
                        .text_color(p.muted)
                        .text_size(ui_px(13.))
                        .font_family(crate::theme::mono_font())
                        .child(value.to_owned()),
                );
            if enabled {
                hover(crate::ui::interactive(row, p).hover(move |s| s.bg(p.raised)))
            } else {
                row
            }
        })
    }

    pub fn row<R>(&mut self, body: impl FnOnce(&mut Self) -> R) -> R {
        self.container(
            div()
                .flex()
                .items_center()
                .flex_wrap()
                .gap_1p5()
                .min_w_0()
                .flex_none(),
            body,
        )
    }
    pub fn dialog_actions<R>(&mut self, body: impl FnOnce(&mut Self) -> R) -> R {
        self.container(
            div()
                .flex()
                .justify_end()
                .flex_wrap()
                .gap_2()
                .pt_3()
                .flex_none(),
            body,
        )
    }
    pub fn stack<R>(&mut self, body: impl FnOnce(&mut Self) -> R) -> R {
        self.container(column(), body)
    }
    pub fn panel<R>(&mut self, body: impl FnOnce(&mut Self) -> R) -> R {
        self.container(
            column()
                .p_3()
                .rounded_lg()
                .border_1()
                .border_color(self.p.border)
                .bg(self.p.panel),
            body,
        )
    }
    pub fn segmented<R>(&mut self, body: impl FnOnce(&mut Self) -> R) -> R {
        self.container(crate::ui::segments(self.p).w_full(), body)
    }
    #[track_caller]
    pub fn seg<T: PartialEq>(&mut self, value: &mut T, option: T, label: impl ToString) -> bool {
        let active = *value == option;
        if self.seg_button(label, active) && !active {
            *value = option;
            true
        } else {
            false
        }
    }
    #[track_caller]
    pub(crate) fn segment_command(&mut self, label: impl ToString, active: bool, command: Command) {
        let label = label.to_string();
        let key = self.key(&label);
        let enabled = self.enabled;
        let node = crate::ui::segment(("seg", key), active, enabled)
            .flex_1()
            .px_0p5()
            .label(label)
            .on_click(self.cx.listener(move |hub, checked: &bool, window, cx| {
                if *checked && hub.dispatch(command.clone(), window, cx) {
                    hub.fields.changed = true;
                }
            }));
        self.push(node);
    }

    #[track_caller]
    pub fn seg_button(&mut self, label: impl ToString, active: bool) -> bool {
        let label = label.to_string();
        let key = self.key(&label);
        let enabled = self.enabled;
        let node = crate::ui::segment(("seg", key), active, enabled)
            .flex_1()
            .px_0p5()
            .label(label)
            .on_click(self.cx.listener(move |hub, _, _, cx| {
                hub.fields.action = Some(key);
                cx.notify();
            }));
        self.push(node);
        self.consume_action(key, enabled)
    }
    fn disclosure(&mut self, id: u64, title: String, open: bool) -> (Stateful<Div>, bool) {
        let expanded = self.fields.expanded.entry(id).or_insert(open);
        if self.fields.action == Some(id) {
            self.fields.action = None;
            *expanded = !*expanded;
        }
        let expanded = *expanded;
        let p = self.p;
        let header = crate::ui::interactive(div().id(("disclosure", id)), p)
            .role(Role::Button)
            .aria_expanded(expanded)
            .aria_label(title.clone())
            .flex()
            .items_center()
            .justify_between()
            .gap_2()
            .w_full()
            .flex_none()
            .min_h(ui_px(32.))
            .px_2p5()
            .rounded_md()
            .hover(move |s| s.bg(p.raised))
            .text_size(ui_px(13.))
            .font_weight(FontWeight::MEDIUM)
            .text_color(p.text)
            .child(div().min_w_0().truncate().child(title))
            .child(crate::ui::icons::icon(
                if expanded { "down" } else { "right" },
                p.dim,
            ))
            .on_click(
                self.cx
                    .listener(move |hub, event: &ClickEvent, window, cx| {
                        if matches!(event, ClickEvent::Mouse(_)) {
                            hub.focus.focus(window, cx);
                        }
                        hub.fields.action = Some(id);
                        cx.notify();
                    }),
            );
        (header, expanded)
    }
    #[track_caller]
    pub fn section<R>(
        &mut self,
        title: impl ToString,
        open: bool,
        body: impl FnOnce(&mut Self) -> R,
    ) -> Option<R> {
        let id = self.key("section");
        let (header, expanded) = self.disclosure(id, title.to_string(), open);
        self.push(header);
        expanded.then(|| {
            self.scope(id, |ui| {
                ui.container(
                    column()
                        .pl_3()
                        .pt_1()
                        .border_l_1()
                        .border_color(ui.p.border),
                    body,
                )
            })
        })
    }
    #[track_caller]
    pub fn card_section<R>(
        &mut self,
        title: impl ToString,
        open: bool,
        body: impl FnOnce(&mut Self) -> R,
    ) -> Option<R> {
        let id = self.key("card-section");
        let (header, is_open) = self.disclosure(id, title.to_string(), open);
        let p = self.p;
        let old = std::mem::take(&mut self.nodes);
        let result = is_open.then(|| {
            self.scope(id, |ui| {
                ui.container(
                    column()
                        .px_2p5()
                        .pb_2p5()
                        .pt_2()
                        .border_t_1()
                        .border_color(ui.p.border),
                    body,
                )
            })
        });
        let children = std::mem::replace(&mut self.nodes, old);
        self.push(
            div()
                .flex()
                .flex_col()
                .w_full()
                .rounded_lg()
                .border_1()
                .border_color(p.border)
                .bg(p.panel)
                .overflow_hidden()
                .child(header)
                .children(children),
        );
        result
    }
    #[track_caller]
    pub fn collapsing<R>(
        &mut self,
        title: impl ToString,
        body: impl FnOnce(&mut Self) -> R,
    ) -> Option<R> {
        self.section(title, false, body)
    }
    #[track_caller]
    pub fn menu(&mut self, title: impl ToString, body: impl FnOnce(&mut Self)) {
        self.section(title, false, |ui| ui.row(body));
    }
    pub fn table<R>(&mut self, key: impl Hash, body: impl FnOnce(&mut Self) -> R) -> R {
        self.scope(key, |ui| {
            ui.stack(|ui| {
                let old = std::mem::take(&mut ui.nodes);
                let previous = std::mem::take(&mut ui.breaks);
                let result = body(ui);
                let rows = std::mem::replace(&mut ui.nodes, old);
                let mut breaks = std::mem::replace(&mut ui.breaks, previous)
                    .into_iter()
                    .peekable();
                let mut row = Vec::new();
                for (i, item) in rows.into_iter().enumerate() {
                    while breaks.next_if_eq(&i).is_some() {
                        ui.flush(&mut row)
                    }
                    row.push(item)
                }
                ui.flush(&mut row);
                result
            })
        })
    }
    fn flush(&mut self, row: &mut Vec<AnyElement>) {
        if !row.is_empty() {
            self.push(
                div()
                    .flex()
                    .flex_wrap()
                    .gap_2()
                    .items_center()
                    .w_full()
                    .border_b_1()
                    .border_color(self.p.border)
                    .pb_1()
                    .children(std::mem::take(row)),
            )
        }
    }
    pub fn end_row(&mut self) {
        self.breaks.push(self.nodes.len())
    }
}
