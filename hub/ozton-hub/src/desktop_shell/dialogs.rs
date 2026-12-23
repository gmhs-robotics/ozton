use navigator::button;

use super::*;
use crate::theme::ui_px;
impl Hub {
    pub(super) fn dialog(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let m = &mut self.model;
        if m.modal_open() {
            self.menu = None;
        }
        let mut ui = Form::new("dialog", p, &mut self.fields, w, cx);
        let mut dismiss = false;
        match self.menu {
            None => m.dialogs(&mut ui),
            Some(Menu::Project) => {
                ui.heading("Project");
                dismiss = m.project_actions(&mut ui);
            }
            Some(Menu::Diagnostics) => {
                ui.heading("Diagnostics");
                m.feedback.status(&mut ui);
            }
            Some(Menu::Source) => {
                ui.heading("Add source");
                if ui.button("Open recording…") {
                    m.open_recording();
                    dismiss = true;
                }
                if ui.button("USB robot") {
                    m.field.add(Source::Usb(Default::default()));
                    dismiss = true;
                }
                if ui.enabled_action(m.project.is_some(), "Simulation") {
                    m.field.add(Source::Simulation(Default::default()));
                    dismiss = true;
                }
                if ui.button("Phone camera") {
                    self.menu = Some(Menu::Phone);
                }
                if dismiss {
                    m.page = Page::Field;
                    m.field.hide_sidebar = false;
                    m.field.show_inspector_drawer = true;
                }
            }
            Some(Menu::Phone) => {
                ui.heading("Phone camera");
                let active = m.field.active;
                m.field.companion_menu(&mut ui);
                if active != m.field.active {
                    dismiss = true;
                    m.page = Page::Field;
                }
                if m.field.pairing_code.is_some() {
                    m.field.pairing_window(&mut ui);
                }
            }
            Some(Menu::Layout) => {
                ui.heading("Session layout");
                dismiss = m.field.layout_menu(&mut ui);
            }
            Some(Menu::Navigation) => {}
        }
        if self.menu.is_some() && ui.button("Close") {
            dismiss = true;
        }
        if dismiss {
            self.menu = None;
        }
        let body = ui.finish();
        let mut overlay = div()
            .absolute()
            .inset_0()
            .bg(rgba(0x00000088))
            .flex()
            .items_center()
            .justify_center()
            .occlude();
        if self.menu == Some(Menu::Navigation) {
            overlay = overlay
                .items_start()
                .justify_start()
                .child(self.navigator(p, cx))
                .child(button("close-nav", "close", "", p, cx, |_| {}));
        } else {
            overlay = overlay.child(
                div()
                    .id("dialog")
                    .w(ui_px(412.))
                    .max_h(relative(0.85))
                    .overflow_y_scroll()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .p_5()
                    .rounded_lg()
                    .child(body),
            );
        }
        overlay
    }
}
