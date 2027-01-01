use gpui::{prelude::*, *};

use super::primitives::{outline_btn, setting_row};
use crate::{shell::Hub, theme::Palette};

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
