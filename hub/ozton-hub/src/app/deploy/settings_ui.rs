use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, Disableable};

use super::LoggingChoice;
use crate::{
    shell::{commands::Command, Hub},
    theme::Palette,
    ui::{Button, SectionBlock},
};

impl Hub {
    pub(super) fn firmware_project_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let deployment = &self.model.deployment;
        let busy = deployment.busy();
        if deployment.root.is_none() {
            return div();
        }

        let logging_available = deployment.preset_available();
        let mut rows = vec![div()
            .flex()
            .flex_wrap()
            .items_center()
            .gap_3()
            .px_4()
            .py_3()
            .child(div().w(crate::theme::ui_px(100.)).child("Logging"))
            .child(
                crate::ui::segments(p).children(
                    [
                        (LoggingChoice::Off, "Off"),
                        (LoggingChoice::Preset, "Preset"),
                        (LoggingChoice::Custom, "Custom"),
                    ]
                    .into_iter()
                    .enumerate()
                    .map(|(idx, (choice, label))| {
                        crate::ui::segment(
                            ("log-choice", idx),
                            deployment.logging_choice() == choice,
                            !busy && (choice != LoggingChoice::Preset || logging_available),
                        )
                        .child(label)
                        .on_click(cx.listener(
                            move |hub, _, window, cx| {
                                hub.dispatch(Command::SetFirmwareLogging(choice), window, cx);
                            },
                        ))
                    }),
                ),
            )
            .when(deployment.logging_choice() == LoggingChoice::Custom, |el| {
                el.child(format!("{} channels", deployment.channel_count()))
                    .when(logging_available, |el| {
                        el.child(
                            Checkbox::new("include-preset")
                                .label("Include project preset")
                                .checked(deployment.logging)
                                .disabled(busy)
                                .on_change(cx.listener(|hub, v: &bool, window, cx| {
                                    hub.dispatch(
                                        Command::SetFirmwareLogging(LoggingChoice::IncludePreset(
                                            *v,
                                        )),
                                        window,
                                        cx,
                                    );
                                })),
                        )
                    })
            })
            .into_any_element()];

        let inherited = self
            .model
            .project
            .as_ref()
            .is_some_and(|p| p.firmware.cold_upload.is_none());
        rows.push(
            div()
                .flex()
                .flex_wrap()
                .gap_3()
                .items_center()
                .px_4()
                .py_3()
                .child(div().w(crate::theme::ui_px(100.)).child("Brain slot"))
                .child(crate::ui::segments(p).children((1..=8u8).map(|slot| {
                    crate::ui::segment(
                        ("source-slot", usize::from(slot)),
                        deployment.target_slot() == slot,
                        !busy,
                    )
                    .child(slot.to_string())
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(Command::SetFirmwareSlot(slot), window, cx);
                    }))
                })))
                .when(
                    deployment.firmware.as_ref().is_some_and(|f| f.differential),
                    |el| {
                        el.child(
                            Checkbox::new("source-cold")
                                .disabled(busy)
                                .checked(deployment.cold)
                                .label(if inherited {
                                    "Refresh base every time · inherited"
                                } else {
                                    "Refresh base every time"
                                })
                                .on_change(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::ToggleColdUpload, window, cx);
                                })),
                        )
                    },
                )
                .into_any_element(),
        );
        rows.push(
            div()
                .px_4()
                .py_2()
                .flex()
                .items_center()
                .flex_wrap()
                .gap_3()
                .child(
                    Button::Quiet
                        .component("firmware-details", true, p)
                        .child(crate::ui::icons::icon(
                            if deployment.advanced_settings {
                                "down"
                            } else {
                                "right"
                            },
                            p.muted,
                        ))
                        .label("Channels, Cargo & SDK")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            let d = &mut hub.model.deployment;
                            d.advanced_settings = !d.advanced_settings;
                            cx.notify();
                        })),
                )
                .into_any_element(),
        );
        if deployment.advanced_settings {
            rows.extend(self.firmware_details(p, cx));
        }

        SectionBlock::new("Project defaults", p)
            .description(
                "Use the Upload menu in the top bar to change settings for one upload or run.",
            )
            .rows(rows)
            .into_div()
    }
}
