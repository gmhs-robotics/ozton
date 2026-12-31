use gpui::{prelude::*, *};
use gpui_component::scroll::ScrollableElement as _;
use ozton_robot::calibration::Calibration;

use crate::{
    shell::Hub,
    theme::Palette,
    ui::{icons::icon, Button},
};

impl Hub {
    pub(crate) fn calibration_view(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let state = &self.model.calibration;
        let busy = state.job.is_some();
        let (sim, real) = state.dataset.counts();
        let current = self
            .model
            .project
            .as_ref()
            .and_then(|p| p.calibration.as_ref());
        let status = if busy {
            "Reading recordings and fitting…"
        } else if sim == 0 || real == 0 {
            "Add at least one of each."
        } else if real == 1 {
            "Training fit only. Add another real run for validation."
        } else {
            "Last real run held out for validation."
        };
        let instruction = "Use completed runs of one route from the same physical start. Recorded starts must be within 75 mm and 5°.";
        let mut body = div()
            .flex()
            .flex_col()
            .min_w_0()
            .gap_3()
            .p_4()
            .child(div().text_color(p.muted).child(instruction))
            .child(div().text_color(p.dim).child("Command replay needs two real runs with clean starts from rest. Log motor requests and shaft feedback for each takeoff, coast and turn."))
            .child(div().text_color(p.dim).child("Optional · Attach an iPhone robot-tag recording to its real run. Capture the full route for motion-based clock alignment."))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .flex_wrap()
                    .child(counter("Simulation", sim, p))
                    .child(counter("Real robot", real, p))
                    .child(div().text_color(p.dim).child(status)),
            );
        for issue in &state.issues {
            body = body.child(div().text_color(p.yellow).child(issue.clone()));
        }
        body = self.calibration_recordings(body, p, cx);
        if let Some(report) = &state.report {
            let mut merged = current.cloned().unwrap_or_default();
            merged.merge(&report.profile);
            let available = report.profile != Calibration::default();
            let staged = current == Some(&merged);
            let status = if !available {
                "No supported changes from these runs."
            } else if staged {
                "Project includes these values."
            } else {
                "Review proposed values before applying."
            };
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .flex_wrap()
                    .gap_3()
                    .child(
                        Button::Primary
                            .component("stage-calibration", available && !staged, p)
                            .child("Apply to project")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.stage_calibration();
                                cx.notify();
                            })),
                    )
                    .child(div().text_color(p.muted).child(status)),
            );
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
            if let Some(diameter) = saved.drive_diameter_m {
                body = body.child(format!("Drive wheel diameter · {:.2} mm", diameter * 1000.));
            }
            if let Some(width) = saved.track_width_m {
                body = body.child(format!("Track width · {:.2} mm", width * 1000.));
            }
            if let Some(r) = saved.battery_resistance_ohm {
                body = body.child(format!("Battery and wiring · {:.1} mΩ", r * 1000.));
            }
            if let Some(grip) = saved.tire_grip_scale {
                body = body.child(format!("Tire grip · {grip:.3}×"));
            }
            if let Some(lateral) = saved.omni_lateral_scale {
                body = body.child(format!("Omni lateral resistance · {lateral:.3}×"));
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
                "{} motors · {} damped joints · {} range sensors · {} IMUs · {} pods",
                saved.motors.len(),
                saved.joint_damping_nm_s_rad.len(),
                saved.ranges.len(),
                saved.gyro_sigma_rad_s.len(),
                saved.wheel_lever_m.len()
            );
            let usage = "Save Project and rebuild firmware to apply the profile to the detected drivetrain. Start a new simulation to use it there.";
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
                    .border_b_1()
                    .border_color(p.border)
                    .px_4()
                    .py_2()
                    .child(div().font_weight(FontWeight::SEMIBOLD).child("Calibration"))
                    .child(
                        Button::Secondary
                            .component("add-calibration", !busy, p)
                            .child(icon("plus", p.text))
                            .child("Add recordings…")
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
