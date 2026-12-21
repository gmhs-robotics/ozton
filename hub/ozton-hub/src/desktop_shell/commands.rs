//! Keyboard commands and Firmware workspace transfers.
use eframe::egui::{self as eg, Key, Modifiers};

use super::Page;
use crate::App;

impl App {
    pub(super) fn shortcuts(&mut self, ctx: &eg::Context) {
        if self.command.is_some() {
            return;
        }
        if ctx.input_mut(|i| {
            i.consume_key(Modifiers::COMMAND, Key::W) || i.consume_key(Modifiers::COMMAND, Key::Q)
        }) {
            self.request_close();
            return;
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::O))
            && !self.recordings.busy()
        {
            self.open_recording();
        }
        if self.project.is_none() {
            return;
        }
        if ctx.input(|i| i.key_pressed(Key::F1))
            || ctx.input_mut(|i| {
                i.consume_key(Modifiers::COMMAND, Key::K)
                    || i.consume_key(Modifiers::COMMAND, Key::P)
            })
        {
            self.open_quick_actions();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::CTRL, Key::Backtick)) {
            self.terminal.toggle();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::B))
            && self.build_blocked().is_none()
        {
            self.start_build();
        }
        if self.page == Page::Deploy
            && ctx
                .input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::U))
            && self.pipeline_blocked().is_none()
        {
            self.start_upload();
        }
        if self.page == Page::Deploy
            && ctx
                .input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::R))
            && self.pipeline_blocked().is_none()
        {
            self.start_run();
        }
        if ctx.input(|i| i.key_pressed(Key::F5)) {
            self.run_recording();
        }
        if self.dirty && ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::S)) {
            self.save();
        }
    }

    pub(super) fn firmware_pipeline(&mut self, ui: &mut eg::Ui) {
        if self.deployment.busy() {
            return;
        }
        ui.menu_button("Build and transfer", |ui| {
            let blocked = self.pipeline_blocked();
            if ui
                .add_enabled(blocked.is_none(), eg::Button::new("Build and upload"))
                .on_hover_text(self.upload_tooltip())
                .on_disabled_hover_text(blocked.unwrap_or_default())
                .clicked()
            {
                self.start_upload();
                ui.close_menu();
            }
            if ui
                .add_enabled(blocked.is_none(), eg::Button::new("Build, upload, and run"))
                .on_hover_text(self.run_tooltip())
                .on_disabled_hover_text(blocked.unwrap_or_default())
                .clicked()
            {
                self.start_run();
                ui.close_menu();
            }
        });
    }
}
