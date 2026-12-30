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
        let Some(root) = deployment.root.clone() else {
            return div();
        };
        let manifest = root.join("Cargo.toml");
        let logging_available = deployment
            .firmware
            .as_ref()
            .is_some_and(|firmware| firmware.logging_available);
        let features = deployment
            .firmware
            .iter()
            .flat_map(|firmware| firmware.features.iter())
            .filter(|feature| feature.as_str() != "logging")
            .chain(deployment.features.iter())
            .collect::<std::collections::BTreeSet<_>>();

        let mut rows = vec![div()
            .flex()
            .flex_wrap()
            .items_center()
            .gap_3()
            .px_4()
            .py_3()
            .child("Logging")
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
                el.child(format!("{} explicit channels", deployment.channel_count()))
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

        for (is_channel, title) in [(true, "Logging channels"), (false, "Cargo features")] {
            if is_channel && deployment.logging_choice() != LoggingChoice::Custom {
                continue;
            }
            let features = features
                .iter()
                .copied()
                .filter(|f| super::selection::channel(f) == is_channel)
                .collect::<Vec<_>>();
            if features.is_empty() {
                continue;
            }
            rows.push(
                div()
                    .px_4()
                    .py_3()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .child(div().font_weight(FontWeight::MEDIUM).child(title))
                    .child(
                        div()
                            .flex()
                            .flex_wrap()
                            .gap_3()
                            .children(features.into_iter().map(|feature| {
                                let selected = deployment.features.contains(feature);
                                let available = deployment
                                    .firmware
                                    .as_ref()
                                    .is_some_and(|firmware| firmware.features.contains(feature));
                                let label = match (feature.as_str(), available) {
                                    ("default", true) => "Default features".into(),
                                    (_, true) if is_channel => channel_label(feature),
                                    (_, true) => feature.clone(),
                                    (_, false) if is_channel => {
                                        format!("{} · unavailable", channel_label(feature))
                                    }
                                    (_, false) => format!("{feature} · unavailable"),
                                };
                                let feature = feature.clone();
                                Checkbox::new(SharedString::from(format!(
                                    "firmware-feature-{feature}"
                                )))
                                .label(label)
                                .checked(selected)
                                .disabled(busy)
                                .on_change(cx.listener(
                                    move |hub, checked: &bool, _, cx| {
                                        let Some(project) = &mut hub.model.project else {
                                            return;
                                        };
                                        let deployment = &mut hub.model.deployment;
                                        if deployment.busy() {
                                            return;
                                        }
                                        if *checked && available {
                                            deployment.features.push(feature.clone());
                                            deployment.features.sort_unstable();
                                            deployment.features.dedup();
                                        } else {
                                            deployment.features.retain(|name| name != &feature);
                                        }
                                        project.firmware.features.clone_from(&deployment.features);
                                        hub.model.dirty = true;
                                        cx.notify();
                                    },
                                ))
                            })),
                    )
                    .into_any_element(),
            );
        }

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
                .child("Upload slot")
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
                                    "Always refresh differential base · app default"
                                } else {
                                    "Always refresh differential base · project"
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
                .flex()
                .flex_wrap()
                .items_center()
                .gap_2()
                .px_4()
                .py_3()
                .child(
                    Button::Quiet
                        .component("firmware-edit-cargo", true, p)
                        .label("Open Cargo.toml")
                        .on_click(move |_, _, cx| cx.open_with_system(&manifest)),
                )
                .child(
                    Button::Quiet
                        .component("firmware-reload-cargo", !busy, p)
                        .label("Reload Cargo settings")
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            match ozton_analysis::deploy::discover(&root) {
                                Ok(firmware) => {
                                    hub.model.deployment.logging &= firmware.logging_available;
                                    hub.model.deployment.firmware = Some(firmware);
                                    hub.model.succeed("Cargo settings reloaded");
                                }
                                Err(error) => hub.model.fail(error),
                            }
                            cx.notify();
                        })),
                )
                .into_any_element(),
        );
        rows.push(self.project_sdk(p, cx));

        SectionBlock::new("V5 release", p)
            .description(match deployment.logging_choice() {
                LoggingChoice::Off=>"No logging requested. Other Cargo features may enable logs.",
                LoggingChoice::Preset=>"The project’s logging feature selects the channels. Check the staged build for the compiled list.",
                _=>"Choose SDK channels for the next build. Staged builds keep their original channels."
            })
            .rows(rows)
            .into_div()
    }
}

fn channel_label(feature: &str) -> String {
    let name = feature
        .split_once("/log-")
        .map_or(feature, |(_, name)| name);
    match name {
        "mcl" => "MCL decisions".into(),
        "mcl-particles" => "MCL particles".into(),
        "custom" => "Custom records".into(),
        _ => {
            let mut label = name.replace('-', " ");
            if let Some(first) = label.get_mut(..1) {
                first.make_ascii_uppercase();
            }
            label
        }
    }
}
