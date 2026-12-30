use super::*;

impl Row {
    pub(super) fn render(
        &self,
        index: usize,
        selected: bool,
        searching: bool,
        p: Palette,
        cx: &Context<Hub>,
    ) -> Stateful<Div> {
        let item = self.item.clone();
        let label = self.name.clone();
        let title = if matches!(item, Item::String(_)) {
            format!("{} · Rest length {}", label, self.note)
        } else {
            label.clone()
        };
        let color = if selected {
            p.accent
        } else if self.depth == 0 {
            p.text
        } else {
            p.muted
        };
        let row = div()
            .id(("feature", index))
            .aria_label(label.clone())
            .flex()
            .items_center()
            .gap_1p5()
            .w_full()
            .h(ui_px(25.))
            .pr_3()
            .pl(ui_px(6. + self.depth as f32 * 14.))
            .text_size(ui_px(13.))
            .text_color(if selected { p.accent } else { p.text })
            .when(selected, |el| el.bg(p.raised))
            .when(self.depth == 0, |el| el.font_weight(FontWeight::MEDIUM))
            .child(div().size(ui_px(13.)).flex_none().when_some(
                self.expanded.filter(|_| !searching),
                |el, open| {
                    el.child(icon_sized(
                        if open { "down" } else { "right" },
                        p.muted,
                        13.,
                    ))
                },
            ))
            .child(icon_sized(self.glyph, color, 14.))
            .child(div().min_w_0().flex_1().truncate().child(label))
            .child(
                div()
                    .text_size(ui_px(11.))
                    .text_color(p.muted)
                    .font_family(crate::theme::mono_font())
                    .child(self.note.clone()),
            )
            .tooltip(move |w, cx| Tooltip::new(title.clone()).build(w, cx));
        if self.expanded.is_some() && searching {
            return row;
        }
        let row = interactive(row, p).hover(move |s| s.bg(p.raised));
        let row = if let Item::String(id) = &item {
            let id = id.clone();
            row.on_hover(cx.listener(move |hub, over: &bool, _, cx| {
                let current = &mut hub.model.robot_ui.hovered_string;
                if *over {
                    *current = Some(id.clone());
                } else if current.as_ref() == Some(&id) {
                    *current = None;
                }
                cx.notify();
            }))
        } else {
            row
        };
        row.on_click(cx.listener(move |hub, e: &ClickEvent, w, cx| {
            hub.focus.focus(w, cx);
            hub.activate_tree_item(&item, e.modifiers().shift);
            cx.notify();
        }))
    }
}
