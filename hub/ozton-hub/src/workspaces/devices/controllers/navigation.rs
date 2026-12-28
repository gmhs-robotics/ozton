use super::*;
use crate::{app::controller::PadButton::*, workspaces::settings::SettingsSection};

impl Hub {
    pub(super) fn input_navigation(&self, p: Palette, cx: &Context<Self>) -> Div {
        let g = self.controller_prompts(p);
        let selector = popup_button(
            Trigger::new("ui-controller")
                .accessibility_label("Controller for Hub navigation")
                .child(
                    div()
                        .truncate()
                        .max_w(ui_px(270.))
                        .child(self.navigation_device_label()),
                )
                .child(icon("down", p.dim)),
            Anchor::TopLeft,
            |hub| {
                hub.model
                    .gamepads
                    .navigation_choices()
                    .into_iter()
                    .map(|(id, name, active)| {
                        toggle_command(name, active, Command::Device(Device::NavigateWith(id)))
                    })
                    .collect()
            },
            p,
            cx,
        );
        let row = div()
            .flex()
            .items_center()
            .flex_wrap()
            .gap_2()
            .px_4()
            .py_2()
            .child(selector)
            .child(div().flex_1())
            .children(
                [
                    ("Controller", SettingsSection::Controller),
                    ("Keyboard", SettingsSection::Keybindings),
                    ("Mouse & 3D", SettingsSection::Viewport),
                ]
                .map(|(label, section)| {
                    Button::Secondary
                        .component(("input-settings", section as usize), true, p)
                        .child(label)
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            hub.dispatch(Command::OpenSettings(section), w, cx);
                        }))
                }),
            );
        let shortcut = self
            .model
            .prefs
            .keybindings
            .display_for(crate::app::keybindings::ShortcutAction::QuickActions);
        let guide = div().flex().flex_col().gap_2().px_4().py_3()
            .text_size(ui_px(13.)).text_color(p.muted)
            .child(div().flex().items_center().flex_wrap().gap_3()
                .child(g.hint(g.stick(false), "Move"))
                .child(g.hint(g.glyph(South), "Select"))
                .child(g.hint(g.glyph(East), "Back"))
                .child(g.hint(g.glyph(North), "Quick actions"))
                .child(g.hint(g.glyph(West), "Keyboard"))
                .child(g.hint(g.menu(), "Drive / navigate")))
            .child("Use the D-pad or left stick to move. Bumpers switch tabs or action groups. Triggers move between controls.")
            .child(div().flex().flex_wrap().items_center().gap_2()
                .child(format!("Active input · {}", self.active_input_label()))
                .child("Tab to move, Enter to select, Esc to go back")
                .when(!shortcut.is_empty(), |el| el.child(
                    div().flex().items_center().gap_1()
                        .child(crate::ui::KbdGroup::from_shortcut(&shortcut, p).compact())
                        .child("Quick actions")
                )));
        SectionBlock::new("Hub navigation", p)
            .description("Automatic follows the current simulation’s primary or partner gamepad, then the first available gamepad.")
            .rows(vec![row.into_any_element(), guide.into_any_element()]).into_div()
    }
}
