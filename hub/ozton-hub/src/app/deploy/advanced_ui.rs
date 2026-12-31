use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, Disableable};

use super::LoggingChoice;
use crate::{shell::Hub, theme::Palette, ui::Button};

impl Hub {
    pub(super) fn firmware_details(&self, cx: &Context<Self>) -> Vec<AnyElement> {
        let deployment = &self.model.deployment;
        let busy = deployment.busy() || deployment.firmware_discovery.is_some();

        let features = deployment
            .firmware
            .iter()
            .flat_map(|firmware| firmware.features.iter())
            .filter(|feature| feature.as_str() != "logging")
            .chain(deployment.features.iter())
            .collect::<std::collections::BTreeSet<_>>();

        let mut rows = Vec::new();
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

        rows
    }

    pub(super) fn firmware_tools(&self, p: Palette, cx: &Context<Self>) -> Vec<AnyElement> {
        let deployment = &self.model.deployment;
        let loading = deployment.firmware_discovery.is_some();
        let Some(root) = deployment.root.clone() else {
            return Vec::new();
        };
        let manifest = root.join("Cargo.toml");
        let mut rows = Vec::new();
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
                        .component("firmware-reload-cargo", !deployment.busy() && !loading, p)
                        .label(if loading {
                            "Loading Cargo settings…"
                        } else {
                            "Reload Cargo settings"
                        })
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.deployment.reload_firmware();
                            cx.notify();
                        })),
                )
                .into_any_element(),
        );
        if let Some(error) = &deployment.firmware_discovery_error {
            rows.push(
                div()
                    .px_4()
                    .py_2()
                    .text_color(p.muted)
                    .child(format!("Could not load Cargo features. {error}"))
                    .into_any_element(),
            );
        }
        rows.push(self.project_sdk(p, cx));
        rows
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
