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
    fn container<R>(&mut self, node: Div, body: impl FnOnce(&mut Self) -> R) -> R {
        let old = std::mem::take(&mut self.nodes);
        let result = body(self);
        let children = std::mem::replace(&mut self.nodes, old);
        if !children.is_empty() {
            self.push(node.children(children));
        }
        result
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
        self.container(
            div()
                .flex()
                .items_center()
                .w_full()
                .gap_0p5()
                .p_0p5()
                .rounded_md()
                .border_1()
                .border_color(self.p.border)
                .bg(self.p.bg),
            body,
        )
    }
    #[track_caller]
    pub fn seg<T: PartialEq>(
        &mut self,
        value: &mut T,
        option: T,
        label: impl ToString,
        active_bg: Rgba,
        active_fg: Rgba,
    ) -> bool {
        let active = *value == option;
        if self.seg_button(label, active, active_bg, active_fg) && !active {
            *value = option;
            true
        } else {
            false
        }
    }
    #[track_caller]
    pub fn seg_button(
        &mut self,
        label: impl ToString,
        active: bool,
        active_bg: Rgba,
        active_fg: Rgba,
    ) -> bool {
        let label = label.to_string();
        let key = self.key(&label);
        let enabled = self.enabled;
        let p = self.p;
        let node = div()
            .id(("seg", key))
            .flex_1()
            .min_w_0()
            .flex()
            .items_center()
            .justify_center()
            .h(ui_px(26.))
            .px_0p5()
            .rounded(ui_px(4.))
            .text_size(ui_px(12.))
            .font_weight(if active {
                FontWeight::SEMIBOLD
            } else {
                FontWeight::MEDIUM
            })
            .bg(if active { active_bg } else { rgba(0x00000000) })
            .text_color(if active { active_fg } else { p.muted })
            .child(div().truncate().child(label))
            .when(!enabled, |el| el.opacity(0.46))
            .when(enabled, |el| {
                el.cursor_pointer()
                    .when(!active, |el| {
                        el.hover(move |s| s.bg(p.raised).text_color(p.text))
                    })
                    .on_click(self.cx.listener(move |hub, _, window, cx| {
                        hub.focus.focus(window, cx);
                        hub.fields.action = Some(key);
                        cx.notify();
                    }))
            });
        self.push(node);
        if enabled && self.fields.action == Some(key) {
            self.fields.action = None;
            self.fields.changed = true;
            true
        } else {
            false
        }
    }
    #[track_caller]
    pub fn section<R>(
        &mut self,
        title: impl ToString,
        open: bool,
        body: impl FnOnce(&mut Self) -> R,
    ) -> Option<R> {
        let title = title.to_string();
        let id = self.key("section");
        let expanded = *self.fields.expanded.entry(id).or_insert(open);
        let p = self.p;
        let header = div()
            .id(("section-hdr", id))
            .flex()
            .items_center()
            .justify_between()
            .w_full()
            .h(ui_px(28.))
            .px_2()
            .rounded_md()
            .cursor_pointer()
            .hover(move |s| s.bg(p.raised))
            .text_size(ui_px(12.))
            .font_weight(FontWeight::MEDIUM)
            .text_color(if expanded { p.text } else { p.muted })
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_1p5()
                    .min_w_0()
                    .child(crate::desktop_shell::icons::icon(
                        if expanded { "down" } else { "right" },
                        p.dim,
                    ))
                    .child(div().truncate().child(title)),
            )
            .on_click(self.cx.listener(move |hub, _, window, cx| {
                hub.focus.focus(window, cx);
                hub.fields.action = Some(id);
                cx.notify();
            }));
        self.push(header);
        if self.fields.action == Some(id) {
            self.fields.action = None;
            self.fields.expanded.insert(id, !expanded);
        }
        self.fields.expanded[&id].then(|| {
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
        let title = title.to_string();
        let id = self.key("card-section");
        let expanded = *self.fields.expanded.entry(id).or_insert(open);
        let p = self.p;
        let old = std::mem::take(&mut self.nodes);
        let header = div()
            .id(("card-hdr", id))
            .flex()
            .items_center()
            .justify_between()
            .w_full()
            .h(ui_px(32.))
            .px_2p5()
            .cursor_pointer()
            .hover(move |s| s.bg(p.raised))
            .text_size(ui_px(12.))
            .font_weight(FontWeight::SEMIBOLD)
            .text_color(p.text)
            .child(title)
            .child(crate::desktop_shell::icons::icon(
                if expanded { "down" } else { "right" },
                p.dim,
            ))
            .on_click(self.cx.listener(move |hub, _, window, cx| {
                hub.focus.focus(window, cx);
                hub.fields.action = Some(id);
                cx.notify();
            }));
        if self.fields.action == Some(id) {
            self.fields.action = None;
            self.fields.expanded.insert(id, !expanded);
        }
        let is_open = self.fields.expanded[&id];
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
