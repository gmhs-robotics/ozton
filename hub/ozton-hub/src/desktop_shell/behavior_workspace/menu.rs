use super::*;
impl Hub {
    pub(super) fn add_menu(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let mut grid = div()
            .id("node-menu")
            .absolute()
            .top_2()
            .right_2()
            .occlude()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .rounded_lg()
            .shadow_lg()
            .w(ui_px(272.))
            .max_h(relative(0.95))
            .overflow_y_scroll()
            .p_2()
            .flex()
            .flex_col()
            .gap_1();
        for row in behaviors::palette().chunks(2) {
            let mut line = div().flex().flex_none().gap_1();
            for (title, op) in row.iter().cloned() {
                line = line.child(
                    div()
                        .id(title)
                        .flex()
                        .flex_1()
                        .items_center()
                        .gap_2()
                        .h(ui_px(30.))
                        .px_2()
                        .cursor_pointer()
                        .rounded_md()
                        .hover(move |s| s.bg(p.raised))
                        .child(div().size(ui_px(8.)).rounded_full().bg(cards::tint(&op, p)))
                        .child(title)
                        .on_click(cx.listener(move |h, _, w, cx| {
                            h.focus.focus(w, cx);
                            h.model.behaviors.add(title, op.clone());
                            cx.notify()
                        })),
                );
            }
            grid = grid.child(line);
        }
        grid
    }
}
