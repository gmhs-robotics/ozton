use gpui_component::scroll::ScrollableElement as _;

use super::*;
use crate::theme::ui_px;

impl Hub {
    pub(super) fn dialog(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let m = &mut self.model;
        if m.modal_open() {
            self.menu = None;
        }
        let mut ui = Form::new("dialog", p, &mut self.fields, w, cx);
        if let Some(menu) = self.menu {
            let title = match menu {
                Menu::Phone => "Phone camera",
            };
            ui.push(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .text_size(ui_px(16.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .child(title)
                    .child(
                        navigator::button(
                            "close-dialog",
                            "close",
                            "",
                            p,
                            ui.cx,
                            commands::Command::CloseMenu,
                        )
                        .accessibility_label("Close dialog")
                        .tooltip("Close (Esc)"),
                    ),
            );
            match menu {
                Menu::Phone => {
                    m.field.companion_menu(&mut ui);
                    if m.field.pairing_code.is_some() {
                        m.field.pairing_window(&mut ui);
                    }
                }
            }
        } else {
            m.dialogs(&mut ui);
        }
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
