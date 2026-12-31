use gpui::{prelude::*, *};

use super::view::heading;
use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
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
        let (_, real) = state.dataset.counts();
        let runs = state.dataset.runs();
        if let Some(first) = runs.first() {
            body = body.child(heading(first.route.clone(), p));
        }
        for (i, run) in runs.iter().enumerate() {
            let role = if run.simulation {
                "Sim"
            } else if real > 1 && runs[i + 1..].iter().all(|r| r.simulation) {
                "Holdout"
            } else {
                "Real"
            };
            let pose = run.start;
            let revision = match run.build[1].as_str() {
                "" | "unknown" => "Revision unknown".to_owned(),
                value => value.chars().take(8).collect(),
            };
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .min_w_0()
                    .child(div().w(ui_px(64.)).text_color(p.accent).child(role))
                    .child(
                        div()
                            .min_w_0()
                            .flex_1()
                            .child(
                                div().truncate().child(
                                    run.path
                                        .file_name()
                                        .unwrap_or_default()
                                        .to_string_lossy()
                                        .into_owned(),
                                ),
                            )
                            .child(div().text_color(p.dim).child(format!(
                                "{:.2} s · ({:.3}, {:.3}) m · {:.1}° · {}",
                                run.duration,
                                pose.x_m,
                                pose.y_m,
                                pose.heading_rad.to_degrees(),
                                revision
                            )))
                            .when_some(run.camera_path(), |row, path| {
                                row.child(div().truncate().text_color(p.green).child(format!(
                                    "iPhone · {}",
                                    path.file_name().unwrap_or_default().to_string_lossy()
                                )))
                            }),
                    )
                    .when(!run.simulation, |row| {
                        row.child(
                            Button::Secondary
                                .component_sized(("phone-run", i), ButtonSize::Sm, true, p)
                                .child(if run.camera_path().is_some() {
                                    "Detach iPhone"
                                } else {
                                    "Attach iPhone…"
                                })
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    hub.model.toggle_phone(i);
                                    cx.notify();
                                })),
                        )
                    })
                    .child(
                        Button::Quiet
                            .component_sized(("remove-run", i), ButtonSize::Sm, true, p)
                            .child("Remove")
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                hub.model.remove_calibration_run(i);
                                cx.notify();
                            })),
                    ),
            );
        }
        body = self.pair_phones(body, p, cx);
        let pending = state.dataset.pending_cameras();
        let recent: Vec<_> = self
            .model
            .runs
            .iter()
            .filter(|entry| {
                !pending.contains(&entry.path)
                    && !runs.iter().any(|run| {
                        run.path == entry.path || run.camera_path() == Some(entry.path.as_path())
                    })
            })
            .take(5)
            .collect();
        if !busy && !recent.is_empty() {
            body = body.child(heading("Recent project recordings".into(), p));
            for (index, entry) in recent.into_iter().enumerate() {
                let path = entry.path.clone();
                body = body.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_3()
                        .child(
                            div().flex_1().min_w_0().truncate().child(
                                path.file_name()
                                    .unwrap_or_default()
                                    .to_string_lossy()
                                    .into_owned(),
                            ),
                        )
                        .child(
                            Button::Secondary
                                .component_sized(("add-run", index), ButtonSize::Sm, true, p)
                                .child("Add")
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    if let Some(root) =
                                        hub.model.root().map(std::path::PathBuf::from)
                                    {
                                        hub.model.fit_calibration(root, vec![path.clone()], None);
                                    }
                                    cx.notify();
                                })),
                        ),
                );
            }
        }

        body
    }
}
