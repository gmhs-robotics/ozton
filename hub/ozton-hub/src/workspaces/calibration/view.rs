use gpui::{prelude::*, *};
use gpui_component::scroll::ScrollableElement as _;
use ozton_robot::calibration::Calibration;

use crate::{
    shell::Hub,
    theme::{Palette, ui_px},
    ui::{Button, icons::icon},
};

impl Hub {
    pub(crate) fn calibration_view(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let state = &self.model.calibration;
        let busy = state.job.is_some();
        let count = state.fit.sessions.len();
        let current = self
            .model
            .project
            .as_ref()
            .and_then(|p| p.calibration.as_ref());
        let instruction = "Include physical recordings from the same route, field and start. Add camera observations when available. Hub runs the full route in Ultra quality and holds out the last physical recording for validation.";
        let mut body = div()
            .flex()
            .flex_col()
            .min_w_0()
            .gap_3()
            .child(div().text_color(p.muted).child(instruction))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .flex_wrap()
                    .child(counter("Sessions", count, p))
                    .child(
                        Button::Primary
                            .component("calibration-fit", !busy && count > 0, p)
                            .child(if busy {
                                "Running calibration…"
                            } else {
                                "Run calibration"
                            })
                            .on_click(cx.listener(|hub, _, _, cx| {
                                let paths = hub.model.calibration.fit.sessions.clone();
                                hub.model.fit_calibration(paths);
                                cx.notify();
                            })),
                    )
                    .when_some(state.fit.baseline.clone(), |row, path| {
                        row.child(
                            Button::Secondary
                                .component("calibration-baseline", true, p)
                                .child("Open simulation baseline")
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    hub.model.open_recordings(vec![path.clone()], Vec::new());
                                    cx.notify();
                                })),
                        )
                    }),
            );
        for issue in &state.fit.issues {
            body = body.child(div().text_color(p.yellow).child(issue.clone()));
        }
        body = self.calibration_recordings(body, p, cx);
        if let Some(report) = &state.fit.report {
            let proposal = report.proposal(current);
            let available = proposal
                .as_ref()
                .is_ok_and(|proposal| !proposal.changes.is_empty());
            let status = match &proposal {
                Err(error) => format!("Could not preview calibration changes · {error}"),
                Ok(_) if report.profile == Calibration::default() => {
                    "No supported changes from these runs.".into()
                }
                Ok(_) if !available => "Project includes these values.".into(),
                Ok(_) => "Review proposed values before applying.".into(),
            };
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .flex_wrap()
                    .gap_3()
                    .child(
                        Button::Primary
                            .component("stage-calibration", available, p)
                            .child("Apply to project")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.stage_calibration();
                                cx.notify();
                            })),
                    )
                    .child(div().text_color(p.muted).child(status)),
            );
            if let Ok(proposal) = proposal {
                if available {
                    body = body
                        .child(heading("Proposed project calibration changes".into(), p))
                        .child(
                            div()
                                .text_color(p.muted)
                                .child("Current override → proposed override"),
                        );
                    for change in proposal.changes {
                        let before = change
                            .before
                            .map_or("Unset".into(), |value| value.to_string());
                        let after = change
                            .after
                            .map_or("Unset".into(), |value| value.to_string());
                        body = body.child(
                            div()
                                .child(div().text_color(p.text).child(change.path))
                                .child(
                                    div()
                                        .text_color(p.muted)
                                        .child(format!("{before} → {after}")),
                                ),
                        );
                    }
                }
            }
            for (name, lines) in &report.sections {
                body = body
                    .child(heading(name.clone(), p))
                    .children(lines.iter().map(|line| {
                        div()
                            .text_color(if line.starts_with("Skipped ") {
                                p.yellow
                            } else {
                                p.muted
                            })
                            .child(line.clone())
                    }));
            }
        }
        if let Some(saved) = current {
            let clear = Button::Secondary
                .component("clear-calibration", !busy, p)
                .child("Clear project calibration")
                .on_click(cx.listener(|hub, _, _, cx| {
                    if let Some(project) = &mut hub.model.project {
                        project.calibration = None;
                        hub.model.dirty = true;
                    }
                    cx.notify();
                }));
            body = body.child(heading("Project calibration".into(), p));
            if let Some(r) = saved.battery_resistance_ohm {
                body = body.child(format!("Battery and wiring · {:.1} mΩ", r * 1000.));
            }
            if !saved.wheels.is_empty() || !saved.smart_ports.is_empty() {
                body = body.child(format!(
                    "{} wheel profiles · {} Smart Port links",
                    saved.wheels.len(),
                    saved.smart_ports.len()
                ));
            }
            for (port, motor) in &saved.motors {
                if let Some(response) = motor.velocity_response_s {
                    body = body.child(format!(
                        "Port {port} · velocity response {:.1} ms",
                        response * 1000.
                    ));
                }
            }
            let counts = format!(
                "{} motors · {} damped joints · {} range sensors · {} IMUs",
                saved.motors.len(),
                saved.joint_damping_nm_s_rad.len(),
                saved.ranges.len(),
                saved.gyro_sigma_rad_s.len()
            );
            let usage = "Save Project and rebuild firmware to apply the profile to the configured drivetrain. Start a new simulation to use it there.";
            body = body.child(counts).child(usage).child(div().child(clear));
        }
        div()
            .size_full()
            .flex()
            .flex_col()
            .min_w_0()
            .min_h_0()
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .pb_3()
                    .child(
                        div()
                            .text_size(ui_px(22.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .child("Calibration"),
                    )
                    .child(
                        Button::Secondary
                            .component("add-calibration", !busy, p)
                            .child(icon("plus", p.text))
                            .child("Add sessions…")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.import_calibration();
                                cx.notify();
                            })),
                    ),
            )
            .child(
                div()
                    .id("calibration-scroll")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scrollbar()
                    .child(body),
            )
    }
}

pub(super) fn heading(title: String, p: Palette) -> Div {
    div()
        .border_t_1()
        .border_color(p.border)
        .pt_3()
        .font_weight(FontWeight::SEMIBOLD)
        .child(title)
}

fn counter(label: &str, count: usize, p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .gap_2()
        .child(icon(
            if count > 0 { "check" } else { "plus" },
            if count > 0 { p.green } else { p.dim },
        ))
        .child(format!("{label} · {count}"))
}
