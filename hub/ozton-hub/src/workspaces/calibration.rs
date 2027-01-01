use std::{path::PathBuf, sync::mpsc};

use gpui::{prelude::*, *};
use gpui_component::scroll::ScrollableElement as _;
use ozton_analysis::calibration::SessionFit;
use ozton_robot::calibration::Calibration;
use ozton_workspace::calibration::fit_sessions;

use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{icons::icon, Button, ButtonSize},
};

#[derive(Default)]
pub(crate) struct Workspace {
    pub(crate) fit: SessionFit,
    pub(crate) job: Option<mpsc::Receiver<SessionFit>>,
}

impl Workspace {
    pub(crate) fn poll(&mut self) {
        let Some(job) = &self.job else { return };
        match job.try_recv() {
            Ok(fit) => self.fit = fit,
            Err(mpsc::TryRecvError::Disconnected) => {
                self.fit.issues.push("Calibration worker stopped".into())
            }
            Err(mpsc::TryRecvError::Empty) => return,
        }
        self.job = None;
    }
}

impl crate::App {
    pub(crate) fn fit_calibration(&mut self, paths: Vec<PathBuf>) -> bool {
        let Some(root) = self.root().map(PathBuf::from) else {
            return false;
        };
        if self.calibration.job.is_some() {
            return false;
        }
        let current = self
            .project
            .as_ref()
            .and_then(|project| project.calibration.clone())
            .unwrap_or_default();
        let (sender, receiver) = mpsc::channel();
        self.calibration.fit = SessionFit {
            sessions: paths.clone(),
            ..Default::default()
        };
        self.calibration.job = Some(receiver);
        std::thread::spawn(move || {
            if sender.send(fit_sessions(&paths, &root, &current)).is_err() {
                crate::app::journal::event(
                    "INFO",
                    "calibration",
                    "Project closed during calibration",
                );
            }
        });
        true
    }

    fn select_calibration_sessions(&mut self, sessions: Vec<PathBuf>) {
        if self.calibration.job.is_none() {
            self.calibration.fit = SessionFit {
                sessions,
                routes: std::mem::take(&mut self.calibration.fit.routes),
                ..Default::default()
            };
        }
    }

    fn import_calibration(&mut self) {
        let Some(root) = self.root().map(PathBuf::from) else {
            return;
        };
        if let Some(paths) = rfd::FileDialog::new()
            .set_directory(crate::project::runs_dir(root.as_ref()))
            .add_filter("OZLOG recordings", &["log", "ozlog"])
            .pick_files()
        {
            let mut selected = self.calibration.fit.sessions.clone();
            for path in paths {
                if !selected.contains(&path) {
                    selected.push(path);
                }
            }
            self.select_calibration_sessions(selected);
        }
    }

    pub(crate) fn stage_calibration(&mut self) {
        let Some(report) = &self.calibration.fit.report else {
            return;
        };
        let Some(project) = self.project.as_mut() else {
            return;
        };
        let proposal = match report.proposal(project.calibration.as_ref()) {
            Ok(proposal) => proposal,
            Err(error) => {
                self.fail(error);
                return;
            }
        };
        if proposal.changes.is_empty() {
            return;
        }
        if let Some(robot) = self.description.draft() {
            if let Err(error) = proposal.profile.check_hardware(robot) {
                self.fail(error);
                return;
            }
        }
        project.calibration = Some(proposal.profile);
        self.dirty = true;
        self.succeed(
            "Calibration staged. Save Project to use it on the next build and simulation.",
        );
    }
}

impl Hub {
    fn calibration_recordings(&self, mut body: Div, p: Palette, cx: &Context<Self>) -> Div {
        let state = &self.model.calibration;
        let busy = state.job.is_some();
        let selected = &state.fit.sessions;
        let mut sessions = selected.clone();
        let simulations = self
            .model
            .root()
            .map(|root| ozton_workspace::project::runs_dir(root).join("simulation"));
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

    pub(crate) fn calibration_view(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let state = &self.model.calibration;
        let busy = state.job.is_some();
        let count = state.fit.sessions.len();
        let current = self
            .model
            .project
            .as_ref()
            .and_then(|p| p.calibration.as_ref());
        let instruction = "Include physical recordings from the same robot, route and field. Add camera observations when available. Hub uses available motion even if a route stops early, runs an Ultra simulation and holds out the last physical recording for validation.";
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

fn heading(title: String, p: Palette) -> Div {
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
