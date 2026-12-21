//! Shared Hub chrome for the launcher, standalone sessions and projects.
use eframe::egui as eg;

use super::Page;
use crate::{
    theme::{self, Palette},
    App,
};

const WORKSPACES: [Page; 4] = [Page::Field, Page::Robot, Page::Runs, Page::Analysis];

impl App {
    pub(super) fn header(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("hub_header")
            .exact_height(48.0)
            .frame(
                eg::Frame::new()
                    .fill(p.panel)
                    .inner_margin(eg::Margin::symmetric(12, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let width = ui.available_width();
                    theme::hub_mark(ui);
                    if self.project.is_none() {
                        if width >= 440.0 {
                            ui.label(eg::RichText::new("Ozton Hub").strong().size(16.0));
                            ui.separator();
                        }
                        ui.selectable_value(&mut self.page, Page::Robot, "Projects");
                        self.workspace_tab(ui, Page::Field);
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            self.workspace_tab(ui, Page::Settings);
                        });
                        return;
                    }
                    let tabs = theme::responsive_layout(ctx.screen_rect().width()).workspace_tabs;
                    self.project_switcher(ui, (width * 0.25).clamp(80.0, 200.0));
                    if tabs {
                        ui.separator();
                        for page in WORKSPACES {
                            self.workspace_tab(ui, page);
                        }
                    } else {
                        eg::ComboBox::from_id_salt("workspace")
                            .width(116.0)
                            .selected_text(self.page.label())
                            .show_ui(ui, |ui| {
                                for page in WORKSPACES {
                                    ui.selectable_value(&mut self.page, page, page.label())
                                        .on_hover_text(page.help());
                                }
                            });
                    }
                    self.header_actions(ui, width, tabs);
                });
            });
    }

    fn header_actions(&mut self, ui: &mut eg::Ui, width: f32, tabs: bool) {
        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
            let compact = width < 520.0;
            let more = match self.page {
                Page::Settings | Page::Tuning if !compact => self.page.label(),
                _ => "More",
            };
            ui.menu_button(more, |ui| {
                if compact {
                    self.menu_page(ui, Page::Deploy);
                }
                self.menu_page(ui, Page::Tuning);
                self.menu_page(ui, Page::Settings);
                ui.separator();
                if !tabs && ui.button("Quick actions    F1").clicked() {
                    self.open_quick_actions();
                    ui.close_menu();
                }
                self.terminal_toggle(ui);
                self.feedback.status(ui);
            });
            if !compact {
                self.workspace_tab(ui, Page::Deploy);
            }
            if tabs
                && ui
                    .button("Actions  F1")
                    .on_hover_text("Search commands and workspaces")
                    .clicked()
            {
                self.open_quick_actions();
            }
            if width >= 700.0 {
                self.usb_indicator(ui);
            }
        });
    }

    fn usb_indicator(&mut self, ui: &mut eg::Ui) {
        use crate::desktop_field::Source;

        let Some(id) = self.field.tabs.iter().find_map(|tab| {
            matches!(&tab.source, Source::Usb(live) if live.active()).then_some(tab.id)
        }) else {
            return;
        };
        let green = Palette::from_ui(ui).green;
        if ui
            .colored_label(green, "USB active")
            .interact(eg::Sense::click())
            .on_hover_text("Show active USB capture")
            .clicked()
        {
            self.field.focus(id);
            self.page = Page::Field;
        }
    }

    fn project_switcher(&mut self, ui: &mut eg::Ui, width: f32) {
        let Some(name) = self.project.as_ref().map(|project| project.name.clone()) else {
            return;
        };
        ui.allocate_ui(eg::vec2(width, 32.0), |ui| {
            eg::ComboBox::from_id_salt("project_switcher")
                .width(width)
                .height((ui.ctx().screen_rect().height() - 80.0).min(480.0))
                .selected_text(&name)
                .truncate()
                .show_ui(ui, |ui| {
                    ui.set_width(272.0);
                    self.project_actions(ui);
                    if self
                        .prefs
                        .recent
                        .iter()
                        .any(|path| Some(path) != self.manifest.as_ref())
                    {
                        ui.separator();
                        self.recent_projects(ui);
                    }
                })
                .response
                .on_hover_text(name);
        });
    }

    fn workspace_tab(&mut self, ui: &mut eg::Ui, page: Page) {
        let p = Palette::from_ui(ui);
        let selected = self.page == page;
        let label = eg::RichText::new(page.label()).color(if selected { p.text } else { p.muted });
        let tab = ui
            .selectable_label(selected, label)
            .on_hover_text(page.help());
        if tab.clicked() {
            self.page = page;
        }
        if selected {
            let y = tab.rect.bottom() + 7.0;
            ui.painter()
                .hline(tab.rect.x_range(), y, eg::Stroke::new(2.0_f32, p.accent));
        }
    }

    fn menu_page(&mut self, ui: &mut eg::Ui, page: Page) {
        if ui
            .selectable_value(&mut self.page, page, page.label())
            .on_hover_text(page.help())
            .clicked()
        {
            ui.close_menu();
        }
    }
}
