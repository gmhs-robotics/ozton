use super::*;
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
        if self.button(format!("{}  {title}", if expanded { "▾" } else { "▸" })) {
            self.fields.expanded.insert(id, !expanded);
        }
        self.fields.expanded[&id].then(|| {
            self.scope(id, |ui| {
                ui.container(column().pl_2().border_l_1().border_color(ui.p.border), body)
            })
        })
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
