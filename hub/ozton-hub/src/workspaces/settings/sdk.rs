use gpui::{prelude::*, *};

use super::primitives::{outline_btn, setting_row};
use crate::{project::sdk, shell::Hub, theme::Palette};

impl Hub {
    pub(crate) fn project_sdk(&self, p: Palette, cx: &Context<Self>) -> AnyElement {
        let app = &self.model;
        let info = app.deployment.sdk.as_ref();
        let updating = app.updating_sdk;
        let can_update = info.is_some_and(|package| package.can_update);
        let ready = !app.busy() && !app.field.tabs.iter().any(|tab| tab.source.streaming());
        let description = match info {
            None if app.root().is_none() => "Open a project to see its Ozton dependency.".into(),
            None => "This project manages its own dependency in Cargo.toml.".into(),
            Some(_) if updating => "Installing the new version alongside the current SDK…".into(),
            Some(_) if can_update && !ready => {
                "Finish active tasks and simulations before updating.".into()
            }
            Some(package) if can_update => format!(
                "Update {} to {}. The previous SDK stays in the project.",
                package.version,
                sdk::VERSION
            ),
            Some(package) => format!("Ozton {} · Pinned in this project", package.version),
        };
        let control = if can_update {
            outline_btn(
                "sdk-update",
                None,
                "Update SDK",
                ready,
                p,
                cx,
                |hub, _, cx| {
                    hub.update_sdk(cx);
                },
            )
            .into_any_element()
        } else {
            div().into_any_element()
        };
        setting_row("Project SDK", description, false, control, p).into_any_element()
    }

    fn update_sdk(&mut self, cx: &mut Context<Self>) {
        let Some(root) = self.model.root().map(ToOwned::to_owned) else {
            return;
        };
        if self.model.busy()
            || self
                .model
                .field
                .tabs
                .iter()
                .any(|tab| tab.source.streaming())
        {
            return;
        }
        self.model.updating_sdk = true;
        let task = cx
            .background_executor()
            .spawn(async move { sdk::update(&root) });
        cx.spawn(async move |hub, cx| {
            let result = task.await;
            let _ = hub.update(cx, |hub, cx| {
                hub.model.updating_sdk = false;
                hub.model.deployment.sdk = hub.model.root().and_then(sdk::package);
                match result {
                    Ok(()) => hub
                        .model
                        .succeed("Project SDK updated. Rebuild before uploading."),
                    Err(error) => hub.model.fail(error),
                }
                cx.notify();
            });
        })
        .detach();
    }
}

impl Hub {
    pub(super) fn toolchain_row(&self, p: Palette, cx: &Context<Self>) -> Div {
        let root = self.model.root().map(ToOwned::to_owned);
        let description = if self.settings.checking_tools {
            "Checking the project toolchain…".to_owned()
        } else if root.is_none() {
            "Open a robot project to check its toolchain.".into()
        } else {
            self.settings.tool_report.as_ref().filter(|(path,_)|Some(path)==root.as_ref())
                .map(|(_,report)|report.clone()).unwrap_or_else(|| "Checks Cargo in this project. Nix can evaluate the project flake and rustup may download the pinned compiler. Only check trusted projects.".into())
        };
        setting_row(
            "Simulation toolchain",
            description,
            false,
            outline_btn(
                "check-project-cargo",
                None,
                "Check Cargo",
                root.is_some() && !self.settings.checking_tools,
                p,
                cx,
                move |hub, _, cx| {
                    let Some(root) = root.clone() else {
                        return;
                    };
                    hub.settings.checking_tools = true;
                    let task = cx.background_executor().spawn(async move {
                        let result = ozton_simulation_runner::check_toolchain(&root)
                            .unwrap_or_else(|e| e.to_string());
                        (root, result)
                    });
                    cx.spawn(async move |hub, cx| {
                        let report = task.await;
                        let _ = hub.update(cx, |hub, cx| {
                            hub.settings.tool_report = Some(report);
                            hub.settings.checking_tools = false;
                            cx.notify();
                        });
                    })
                    .detach();
                },
            ),
            p,
        )
    }
}
