use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, Disableable};

use super::LoggingChoice;
use crate::{
    shell::{commands::Command, Hub},
    theme::{ui_px, Palette},
    ui::{self, Button, ButtonSize, SectionBlock},
};

impl Hub {
    pub(super) fn firmware_project_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let mut rows = vec![self.firmware_controls(p, cx).into_any_element()];
        rows.extend(self.firmware_tools(p, cx));
        SectionBlock::new("Build settings", p).rows(rows).into_div()
    }

    // The toolbar and Firmware page edit the same project via the same controls.
    pub(crate) fn firmware_controls(&self, p: Palette, cx: &Context<Self>) -> Div {
        let d = &self.model.deployment;
        let Some(firmware) = d.firmware.as_ref() else {
            return div()
                .p_3()
                .child("Open a firmware project to edit settings");
        };
        let busy = d.busy();
        let custom = d.logging_choice() == LoggingChoice::Custom;
        let row = |name: &'static str| {
            div()
                .flex()
                .flex_wrap()
                .items_center()
                .justify_between()
                .gap_2()
                .child(div().text_color(p.muted).child(name))
        };
        let slots = ui::segments(p).children((1..=8u8).map(|slot| {
            ui::segment(
                ("source-slot", usize::from(slot)),
                d.target_slot() == slot,
                !busy,
            )
            .w(ui_px(27.))
            .child(slot.to_string())
            .on_click(cx.listener(move |hub, _, window, cx| {
                hub.dispatch(Command::SetFirmwareSlot(slot), window, cx);
            }))
        }));
        let choices = [
            (LoggingChoice::Off, "Off"),
            (LoggingChoice::Preset, "Preset"),
            (LoggingChoice::Custom, "Custom"),
        ];
        let logging = ui::segments(p).children(choices.into_iter().enumerate().map(
            |(idx, (choice, label))| {
                let cmd = Command::SetFirmwareLogging(choice);
                ui::segment(
                    ("log-choice", idx),
                    d.logging_choice() == choice,
                    cmd.enabled(self),
                )
                .w(ui_px(76.))
                .child(label)
                .on_click(cx.listener(move |hub, _, window, cx| {
                    hub.dispatch(cmd.clone(), window, cx);
                }))
            },
        ));
        let details = if custom {
            format!("{} channels & Cargo features", d.channel_count())
        } else {
            "Cargo features".into()
        };
        div()
            .flex()
            .flex_col()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_3()
                    .px_4()
                    .pt_3()
                    .pb_2()
                    .child(row("Brain slot").child(slots))
                    .child(row("Logging").child(logging))
                    .when(custom && d.preset_available(), |el| {
                        el.child(
                            Checkbox::new("include-preset")
                                .label("Include project preset")
                                .checked(d.logging)
                                .disabled(busy)
                                .on_change(cx.listener(|hub, v: &bool, w, cx| {
                                    hub.dispatch(
                                        Command::SetFirmwareLogging(LoggingChoice::IncludePreset(
                                            *v,
                                        )),
                                        w,
                                        cx,
                                    );
                                })),
                        )
                    })
                    .when(firmware.differential, |el| {
                        el.child(
                            Checkbox::new("source-cold")
                                .label("Refresh differential base")
                                .checked(d.cold)
                                .disabled(busy)
                                .on_change(cx.listener(|hub, _, w, cx| {
                                    hub.dispatch(Command::ToggleColdUpload, w, cx);
                                })),
                        )
                    }),
            )
            .child(
                div().flex().px_2().pb_2().child(
                    Button::Quiet
                        .component_sized("firmware-details", ButtonSize::Sm, !busy, p)
                        .child(ui::icons::icon(
                            if d.advanced_settings { "down" } else { "right" },
                            p.muted,
                        ))
                        .label(details)
                        .on_click(cx.listener(|hub, _, _, cx| {
                            let d = &mut hub.model.deployment;
                            d.advanced_settings = !d.advanced_settings;
                            cx.notify();
                        })),
                ),
            )
            .when(d.advanced_settings, |el| {
                el.children(self.firmware_details(cx))
            })
    }
}
