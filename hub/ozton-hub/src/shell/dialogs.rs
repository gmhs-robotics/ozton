use gpui_component::scroll::ScrollableElement as _;

use super::*;
use crate::theme::ui_px;

impl Hub {
    pub(super) fn dialog(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let mut ui = Form::new("dialog", p, &mut self.fields, w, cx);
        self.model.dialogs(&mut ui);
        div()
            .absolute()
            .inset_0()
            .bg(rgba(0x00000055))
            .flex()
            .items_center()
            .justify_center()
            .px_4()
            .occlude()
            .child(
                div()
                    .overflow_y_scrollbar()
                    .id("dialog")
                    .w_full()
                    .h_auto()
                    .max_w(ui_px(440.))
                    .max_h(relative(0.85))
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .p_6()
                    .rounded_lg()
                    .shadow_lg()
                    .child(ui.finish()),
            )
    }
}
