use gpui::{prelude::*, *};

use crate::{
    shell::Hub,
    theme::Palette,
    ui::{Button, ButtonSize},
};

impl Hub {
    pub(super) fn calibration_recordings(
        &self,
        mut body: Div,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let state = &self.model.calibration;
        let busy = state.job.is_some();
        let selected = &state.fit.sessions;
        let mut sessions = selected.clone();
        let simulations = self.model.root().map(|root| {
            ozton_workspace::project::runs_dir(root).join("simulation")
        });
        for path in self
            .model
            .field
            .session_views()
            .filter_map(|(_, tab)| {
                tab.recording_path()
                    .or_else(|| self.model.field.capture_path(tab.id))
            })
            .chain(self.model.runs.iter().map(|entry| entry.path.as_path()))
        {
            if simulations
                .as_ref()
                .is_some_and(|directory| path.starts_with(directory))
            {
                continue;
            }
            if !sessions.iter().any(|existing| existing == path) {
                sessions.push(path.to_owned());
            }
        }
        if sessions.len() > selected.len() {
            let all = sessions.clone();
            body = body.child(
                Button::Secondary
                    .component("calibration-all", !busy, p)
                    .child("Use all sessions")
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.select_calibration_sessions(all.clone());
                        cx.notify();
                    })),
            );
        }
        for (index, path) in sessions.into_iter().enumerate() {
            let included = selected.contains(&path);
            let name = path
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned();
            let routes = state.fit.routes.get(&path).or_else(|| {
                self.model
                    .runs
                    .iter()
                    .find(|entry| entry.path == path)?
                    .routes
                    .as_ref()
            });
            let name = match routes {
                Some(routes) if !routes.is_empty() => format!("{routes} · {name}"),
                _ => name,
            };
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .min_w_0()
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .truncate()
                            .text_color(if included { p.text } else { p.dim })
                            .child(name),
                    )
                    .child(
                        Button::Quiet
                            .component_sized(
                                ("calibration-session", index),
                                ButtonSize::Sm,
                                !busy,
                                p,
                            )
                            .child(if included { "Remove" } else { "Include" })
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                let mut next = hub.model.calibration.fit.sessions.clone();
                                if included {
                                    next.retain(|value| value != &path);
                                } else {
                                    next.push(path.clone());
                                }
                                hub.model.select_calibration_sessions(next);
                                cx.notify();
                            })),
                    ),
            );
        }
        body
    }
}
