//! Interactive tuning uses the shared numerical engine; it never deploys gains.
use std::{
    fs::File,
    io::BufReader,
    path::{Path, PathBuf},
    sync::mpsc,
    thread,
};

use eframe::egui as eg;
use ozton_analysis::{calibration, coast_fit, csv, description, drivetrain_fit, tuning};
use ozton_sim_core::{FieldRegistry, PhysicsParams, RobotCadBundle, SimRobotSpec};
use ozton_sim_opt::{
    calibrate_from_logs, run_parallel_batch, BatchReport, BatchRolloutConfig, CalibrationConfig,
    CalibrationReport,
};
use serde_json::{json, Value};

use crate::{log::Session, theme, theme::Palette};

pub struct Tuning {
    method: usize,
    channels: [String; 3],
    search: String,
    start: f64,
    end: f64,
    age: f64,
    dt: f64,
    delay: f64,
    lambda: f64,
    initial: f64,
    target: f64,
    band: f64,
    calibration: Option<PathBuf>,
    experiment: String,
    result: Option<Result<Value, String>>,
    initialized: bool,
    sim_tab: usize,
    sim_log_path: Option<PathBuf>,
    cal_max_iters: usize,
    cal_holdout: f64,
    cal_rx: Option<mpsc::Receiver<Result<CalibrationReport, String>>>,
    cal_result: Option<Result<CalibrationReport, String>>,
    cal_save_status: Option<(bool, String)>,
    batch_runs: usize,
    batch_route: String,
    batch_field: String,
    batch_jitter_mm: f64,
    batch_heading_jitter_deg: f64,
    batch_duration_s: f64,
    batch_workers: usize,
    batch_rx: Option<mpsc::Receiver<Result<BatchReport, String>>>,
    batch_result: Option<Result<BatchReport, String>>,
}

impl Default for Tuning {
    fn default() -> Self {
        let default_workers = thread::available_parallelism()
            .map(|n| n.get().clamp(1, 8))
            .unwrap_or(4);
        Self {
            method: 0,
            channels: Default::default(),
            search: String::new(),
            start: 0.0,
            end: 0.0,
            age: 0.1,
            dt: 0.01,
            delay: 0.15,
            lambda: 0.25,
            initial: 0.0,
            target: 1.0,
            band: 0.05,
            calibration: None,
            experiment: String::new(),
            result: None,
            initialized: false,
            sim_tab: 0,
            sim_log_path: None,
            cal_max_iters: 120,
            cal_holdout: 0.25,
            cal_rx: None,
            cal_result: None,
            cal_save_status: None,
            batch_runs: 8,
            batch_route: "blue_right".into(),
            batch_field: "override_match".into(),
            batch_jitter_mm: 15.0,
            batch_heading_jitter_deg: 2.0,
            batch_duration_s: 15.0,
            batch_workers: default_workers,
            batch_rx: None,
            batch_result: None,
        }
    }
}

fn parameter(ui: &mut eg::Ui, name: &str, v: &mut f64, unit: &str) {
    ui.horizontal(|ui| {
        ui.label(name);
        ui.add(
            eg::DragValue::new(v)
                .speed(0.01)
                .suffix(unit)
                .fixed_decimals(4),
        );
    });
}

impl Tuning {
    pub fn ui(
        &mut self,
        ui: &mut eg::Ui,
        session: Option<&Session>,
        root: Option<&Path>,
        loaded_log: Option<&Path>,
    ) -> Option<PhysicsParams> {
        self.poll_background();
        crate::theme::section(
            ui,
            "Calibration & tuning",
            "Choose a measured experiment. Results are candidates, not deployed settings.",
        );
        if crate::theme::tabs(
            ui,
            &mut self.method,
            &[
                "Reference calibration",
                "Response / PI",
                "Feedforward",
                "Tracking error",
                "Step response",
                "Drive load",
                "Pulse response",
                "Coast / stopping",
            ],
        ) {
            self.result = None;
        }
        ui.separator();
        if self.method == 0 {
            ui.heading("Reference calibration CSV");
            ui.label("Fit wheel diameter, track width, tracking-wheel offsets, range noise/bias and voltage feedforward.");
            if ui.button("Choose calibration CSV…").clicked() {
                self.calibration = rfd::FileDialog::new()
                    .add_filter("CSV", &["csv"])
                    .pick_file();
                self.result = None;
            }
            if let Some(path) = &self.calibration {
                ui.label(path.display().to_string());
            }
            ui.horizontal(|ui| {
                ui.label("Experiment (optional)");
                ui.text_edit_singleline(&mut self.experiment);
            });
            ui.collapsing("Input format", |ui| {
                ui.monospace(csv::CSV_HEADER);
                ui.monospace(calibration::COLUMNS);
            });
            if ui
                .add_enabled(
                    self.calibration.is_some(),
                    eg::Button::new("Fit calibration"),
                )
                .clicked()
            {
                if let Some(path) = &self.calibration {
                    self.result = Some(File::open(path).map_err(|e| e.to_string()).and_then(|f| {
                        let data = csv::read(
                            BufReader::new(f),
                            (!self.experiment.trim().is_empty()).then_some(self.experiment.trim()),
                        )
                        .map_err(|e| e.to_string())?;
                        Ok(json!({"estimates": calibration::fit(&data).map_err(|e| e.to_string())?, "source": path}))
                    }));
                }
            }
        } else if self.method >= 5 {
            if let Some(s) = session {
                if !self.initialized {
                    self.end = s.duration;
                    self.initialized = true;
                }
                if self.method == 5 {
                    ui.label(
                        "Select a clean straight interval. Infers drive ports from robot.yaml.",
                    );
                    parameter(ui, "Start", &mut self.start, " s");
                    parameter(ui, "End", &mut self.end, " s");
                    if ui.button("Use complete recording").clicked() {
                        self.start = 0.0;
                        self.end = s.duration;
                    }
                    if ui
                        .add_enabled(root.is_some(), eg::Button::new("Fit drive load"))
                        .clicked()
                    {
                        if let Some(project_root) = root {
                            self.result = Some(
                                description::Robot::read(&description::source_path(project_root))
                                    .map_err(|e| e.to_string())
                                    .and_then(|r| {
                                        drivetrain_fit::load(s, &r, self.start, self.end)
                                    }),
                            );
                        }
                    }
                } else if self.method == 6 {
                    ui.label("Fit open-loop drive pulses independently by side and measure braking/coasting distance.");
                    if ui.button("Fit pulse response").clicked() {
                        self.result = Some(drivetrain_fit::pulses(s));
                    }
                } else {
                    ui.label("Analyze coast deceleration and stopping overshoot in recorded DRIVE logs to recommend StoppingConfig parameters.");
                    if ui.button("Fit coast / stopping").clicked() {
                        self.result = Some(coast_fit::fit_coast(s));
                    }
                }
            } else {
                ui.label("Open a recorded experiment first.");
            }
        } else if let Some(s) = session {
            if !self.initialized {
                self.end = s.duration;
                self.initialized = true;
            }
            let labels: &[&str] = match self.method {
                1 => &["Command / applied input", "Measured physical response"],
                2 => &[
                    "Measured speed (m/s)",
                    "Acceleration (m/s²)",
                    "Applied voltage (V)",
                ],
                3 => &["Target", "Measured response"],
                _ => &["Measured response"],
            };
            ui.horizontal(|ui| {
                ui.label("Channel filter");
                ui.text_edit_singleline(&mut self.search);
            });
            let filter = self.search.to_lowercase();
            for (i, label) in labels.iter().enumerate() {
                ui.label(*label);
                eg::ComboBox::from_id_salt(("tune_channel", i))
                    .width(ui.available_width().min(600.0))
                    .selected_text(if self.channels[i].is_empty() {
                        "Select channel"
                    } else {
                        self.channels[i].as_str()
                    })
                    .show_ui(ui, |ui| {
                        eg::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
                            for channel in s
                                .series
                                .keys()
                                .filter(|k| k.to_lowercase().contains(&filter))
                            {
                                ui.selectable_value(
                                    &mut self.channels[i],
                                    channel.clone(),
                                    channel,
                                );
                            }
                        });
                    });
            }
            ui.separator();
            ui.label("Experiment interval (session-relative seconds)");
            parameter(ui, "Start", &mut self.start, " s");
            parameter(ui, "End", &mut self.end, " s");
            if ui.button("Use complete recording").clicked() {
                self.start = 0.0;
                self.end = s.duration;
            }
            match self.method {
                1 => {
                    parameter(ui, "Sample period", &mut self.dt, " s");
                    parameter(ui, "Maximum delay", &mut self.delay, " s");
                    parameter(
                        ui,
                        "Desired closed-loop time constant",
                        &mut self.lambda,
                        " s",
                    );
                }
                2 | 3 => parameter(ui, "Maximum alignment age", &mut self.age, " s"),
                _ => {
                    parameter(ui, "Initial response", &mut self.initial, "");
                    parameter(ui, "Target response", &mut self.target, "");
                    parameter(ui, "Settling band fraction", &mut self.band, "");
                }
            }
            let ready = labels
                .iter()
                .enumerate()
                .all(|(i, _)| s.series.contains_key(&self.channels[i]));
            if ui
                .add_enabled(ready, eg::Button::new("Calculate"))
                .clicked()
            {
                let [a, b, c] = &self.channels;
                self.result = Some(match self.method {
                    1 => tuning::response(
                        s,
                        a,
                        b,
                        self.start,
                        self.end,
                        self.dt,
                        self.delay,
                        self.lambda,
                    ),
                    2 => tuning::feedforward(s, a, b, c, self.start, self.end, self.age),
                    3 => tuning::error(s, a, b, self.start, self.end, self.age),
                    _ => tuning::step(
                        s,
                        a,
                        self.start,
                        self.end,
                        self.initial,
                        self.target,
                        self.band,
                    ),
                });
            }
            ui.label("Use clean experiments and verify channel units. Do not fit collisions, saturation or estimator jumps.");
        } else {
            ui.label("Open a run from the File menu or run library to select telemetry channels.");
        }
        if let Some(result) = &self.result {
            ui.separator();
            crate::theme::eyebrow(ui, "FIT RESULTS");
            match result {
                Ok(value) => {
                    if ui.button("Export result…").clicked() {
                        if let Some(path) = rfd::FileDialog::new()
                            .set_file_name("tuning-result.json")
                            .save_file()
                        {
                            if let Err(e) = crate::write_json(&path, value) {
                                ui.colored_label(crate::theme::Palette::from_ui(ui).red, e);
                            }
                        }
                    }
                    crate::value_ui(ui, value);
                }
                Err(e) => {
                    ui.colored_label(crate::theme::Palette::from_ui(ui).red, e);
                }
            }
        }

        ui.add_space(10.0);
        self.sim_opt_ui(ui, root, loaded_log)
    }

    fn poll_background(&mut self) {
        if let Some(rx) = &self.cal_rx {
            match rx.try_recv() {
                Ok(res) => {
                    self.cal_rx = None;
                    self.cal_result = Some(res);
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.cal_rx = None;
                    self.cal_result = Some(Err("Calibration worker thread stopped".into()));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if let Some(rx) = &self.batch_rx {
            match rx.try_recv() {
                Ok(res) => {
                    self.batch_rx = None;
                    self.batch_result = Some(res);
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.batch_rx = None;
                    self.batch_result = Some(Err("Batch rollout worker thread stopped".into()));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
    }

    fn sim_opt_ui(
        &mut self,
        ui: &mut eg::Ui,
        root: Option<&Path>,
        loaded_log: Option<&Path>,
    ) -> Option<PhysicsParams> {
        let p = Palette::from_ui(ui);
        let mut saved_params = None;
        ui.separator();
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Simulator Calibration & Parallel Batch");
            theme::tabs(
                ui,
                &mut self.sim_tab,
                &[
                    "Calibrate Physics from Recording",
                    "Parallel Monte Carlo Batch",
                ],
            );
            ui.separator();

            if self.sim_tab == 0 {
                saved_params = self.sim_calibrate_ui(ui, root, loaded_log, p);
            } else {
                self.sim_batch_ui(ui, root, p);
            }
        });
        saved_params
    }

    fn sim_calibrate_ui(
        &mut self,
        ui: &mut eg::Ui,
        root: Option<&Path>,
        loaded_log: Option<&Path>,
        p: Palette,
    ) -> Option<PhysicsParams> {
        let mut saved_params = None;
        let effective_log = self
            .sim_log_path
            .as_deref()
            .or(loaded_log)
            .map(Path::to_path_buf);

        ui.label("Fit PhysicsParams against real robot MOTOR / DRIVE / IMU / CALIBRATION_PULSE telemetry in a .log recording.");
        ui.horizontal_wrapped(|ui| {
            if ui.button("Pick .log recording…").clicked() {
                let mut dialog = rfd::FileDialog::new().add_filter("Ozton logs", &["log"]);
                if let Some(home) = std::env::var_os("HOME").map(PathBuf::from) {
                    let runs = home.join("Documents").join("robot-runs");
                    if runs.is_dir() {
                        dialog = dialog.set_directory(runs);
                    }
                }
                if let Some(path) = dialog.pick_file() {
                    self.sim_log_path = Some(path);
                    self.cal_save_status = None;
                }
            }
            if self.sim_log_path.is_some()
                && loaded_log.is_some()
                && ui.button("Use currently loaded log").clicked()
            {
                self.sim_log_path = None;
                self.cal_save_status = None;
            }
            if let Some(path) = &effective_log {
                ui.monospace(path.display().to_string());
            } else {
                ui.colored_label(p.dim, "No .log recording selected");
            }
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("Max iterations");
            ui.add(eg::DragValue::new(&mut self.cal_max_iters).range(20..=500));
            ui.label("Holdout fraction");
            ui.add(
                eg::DragValue::new(&mut self.cal_holdout)
                    .speed(0.01)
                    .range(0.05..=0.5)
                    .fixed_decimals(2),
            );
        });

        let busy = self.cal_rx.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !busy && effective_log.is_some(),
                    eg::Button::new("Calibrate Physics"),
                )
                .clicked()
            {
                if let Some(log_path) = effective_log {
                    match root
                        .ok_or_else(|| "Open a project with cad/robot.ozcad/ first".to_owned())
                        .and_then(|r| SimRobotSpec::discover(r).map_err(|e| e.to_string()))
                    {
                        Ok(spec) => {
                            let cfg = CalibrationConfig {
                                max_iterations: self.cal_max_iters,
                                holdout_fraction: self.cal_holdout,
                                ..CalibrationConfig::default()
                            };
                            let (tx, rx) = mpsc::channel();
                            self.cal_rx = Some(rx);
                            self.cal_save_status = None;
                            thread::spawn(move || {
                                let res = calibrate_from_logs(&spec, &[log_path], &cfg)
                                    .map_err(|e| e.to_string());
                                let _ = tx.send(res);
                            });
                        }
                        Err(e) => {
                            self.cal_save_status = Some((false, e));
                        }
                    }
                }
            }
            if busy {
                ui.spinner();
                ui.colored_label(p.yellow, "Calibrating physics parameters…");
            }
        });

        if let Some((ok, msg)) = &self.cal_save_status {
            ui.colored_label(if *ok { p.green } else { p.red }, msg);
        }

        if let Some(res) = &self.cal_result {
            ui.separator();
            match res {
                Ok(rep) => {
                    theme::eyebrow(ui, "CALIBRATION REPORT");
                    eg::Grid::new("sim_cal_report_grid")
                        .spacing([14.0, 5.0])
                        .show(ui, |ui| {
                            ui.label("Train RMSE");
                            ui.monospace(format!(
                                "{:.4} -> {:.4}",
                                rep.train_rmse_before, rep.train_rmse_after
                            ));
                            ui.end_row();
                            ui.label("Holdout RMSE");
                            ui.monospace(format!(
                                "{:.4} -> {:.4}",
                                rep.holdout_rmse_before, rep.holdout_rmse_after
                            ));
                            ui.end_row();
                            ui.label("Samples / Iterations");
                            ui.monospace(format!(
                                "{} samples · {} iters",
                                rep.samples_used, rep.iterations
                            ));
                            ui.end_row();
                            ui.label("Fitted Mass / Drag");
                            ui.monospace(format!(
                                "{:.2} kg · c_rr {:.3} · visc {:.3}",
                                rep.fitted_params.mass_kg,
                                rep.fitted_params.rolling_resistance_coeff,
                                rep.fitted_params.viscous_lin_drag
                            ));
                            ui.end_row();
                            ui.label("Fitted Grip / Mechanics");
                            ui.monospace(format!(
                                "mu_long {:.3} · mu_lat_omni {:.3} · eff {:.3} · torque {:.3}x",
                                rep.fitted_params.mu_long_peak,
                                rep.fitted_params.mu_lat_omni,
                                rep.fitted_params.transmission_efficiency,
                                rep.fitted_params.motor_torque_scale
                            ));
                            ui.end_row();
                        });
                    for note in &rep.notes {
                        ui.label(eg::RichText::new(note).small().color(p.dim));
                    }
                    if let Some(project_root) = root {
                        if theme::primary(ui, "Save to CAD overrides").clicked() {
                            match RobotCadBundle::load_from_project(project_root) {
                                Ok(mut bundle) => {
                                    bundle.overrides.physics = Some(rep.fitted_params);
                                    match bundle.save_overrides() {
                                        Ok(()) => {
                                            self.cal_save_status = Some((
                                                true,
                                                format!(
                                                    "Saved fitted PhysicsParams to {}",
                                                    bundle
                                                        .bundle_dir
                                                        .join("overrides.json")
                                                        .display()
                                                ),
                                            ));
                                            saved_params = Some(rep.fitted_params);
                                        }
                                        Err(e) => {
                                            self.cal_save_status = Some((
                                                false,
                                                format!("Failed to save CAD overrides: {e}"),
                                            ));
                                        }
                                    }
                                }
                                Err(e) => {
                                    self.cal_save_status = Some((
                                        false,
                                        format!("No Onshape CAD bundle found to update: {e}"),
                                    ));
                                }
                            }
                        }
                    }
                }
                Err(err) => {
                    ui.colored_label(p.red, err);
                }
            }
        }
        saved_params
    }

    fn sim_batch_ui(&mut self, ui: &mut eg::Ui, root: Option<&Path>, p: Palette) {
        ui.label("Run headless Monte Carlo autonomous rollouts in parallel with deterministic per-seed pose jitter.");
        let routes: Vec<String> = root
            .and_then(|r| SimRobotSpec::discover(r).ok())
            .map(|s| s.start_poses.keys().cloned().collect())
            .filter(|v: &Vec<String>| !v.is_empty())
            .unwrap_or_else(|| {
                ["blue_right", "red_left", "skills", "default"]
                    .into_iter()
                    .map(str::to_owned)
                    .collect()
            });
        if !routes.contains(&self.batch_route) {
            if let Some(first) = routes.first() {
                self.batch_route = first.clone();
            }
        }

        eg::Grid::new("sim_batch_cfg_grid")
            .spacing([12.0, 5.0])
            .show(ui, |ui| {
                ui.label("Run Count");
                ui.add(eg::DragValue::new(&mut self.batch_runs).range(1..=64));
                ui.end_row();

                ui.label("Field");
                eg::ComboBox::from_id_salt("batch_field")
                    .selected_text(&self.batch_field)
                    .show_ui(ui, |ui| {
                        for &id in FieldRegistry::list_ids() {
                            ui.selectable_value(&mut self.batch_field, id.to_owned(), id);
                        }
                    });
                ui.end_row();

                ui.label("Route");
                eg::ComboBox::from_id_salt("batch_route")
                    .selected_text(&self.batch_route)
                    .show_ui(ui, |ui| {
                        for r in &routes {
                            ui.selectable_value(&mut self.batch_route, r.clone(), r);
                        }
                    });
                ui.end_row();

                ui.label("Pose Jitter");
                ui.horizontal(|ui| {
                    ui.add(
                        eg::DragValue::new(&mut self.batch_jitter_mm)
                            .speed(0.5)
                            .range(0.0..=150.0)
                            .suffix(" mm"),
                    );
                    ui.add(
                        eg::DragValue::new(&mut self.batch_heading_jitter_deg)
                            .speed(0.2)
                            .range(0.0..=30.0)
                            .suffix(" °"),
                    );
                });
                ui.end_row();

                ui.label("Duration / Workers");
                ui.horizontal(|ui| {
                    ui.add(
                        eg::DragValue::new(&mut self.batch_duration_s)
                            .speed(0.5)
                            .range(1.0..=120.0)
                            .suffix(" s"),
                    );
                    ui.label("Workers");
                    ui.add(eg::DragValue::new(&mut self.batch_workers).range(1..=16));
                });
                ui.end_row();
            });

        let busy = self.batch_rx.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !busy && root.is_some(),
                    eg::Button::new("Run Parallel Batch"),
                )
                .clicked()
            {
                if let Some(project_root) = root {
                    let seeds: Vec<u64> = (0..self.batch_runs as u64)
                        .map(|i| 0x2800_2A00_0000_0001u64.wrapping_add(i))
                        .collect();
                    let cfg = BatchRolloutConfig {
                        project_root: project_root.to_path_buf(),
                        field_id: self.batch_field.clone(),
                        route: self.batch_route.clone(),
                        duration_s: self.batch_duration_s,
                        seeds,
                        pose_jitter_m: self.batch_jitter_mm / 1000.0,
                        heading_jitter_rad: self.batch_heading_jitter_deg.to_radians(),
                        workers: self.batch_workers,
                    };
                    let (tx, rx) = mpsc::channel();
                    self.batch_rx = Some(rx);
                    thread::spawn(move || {
                        let res = run_parallel_batch(&cfg).map_err(|e| e.to_string());
                        let _ = tx.send(res);
                    });
                }
            }
            if busy {
                ui.spinner();
                ui.colored_label(p.yellow, "Running parallel batch rollouts…");
            }
        });

        if let Some(res) = &self.batch_result {
            ui.separator();
            match res {
                Ok(rep) => {
                    theme::eyebrow(ui, "BATCH SUMMARY");
                    ui.horizontal_wrapped(|ui| {
                        ui.monospace(format!(
                            "Completed: {}/{} ({:.1}%)",
                            rep.completed_runs,
                            rep.total_runs,
                            rep.completion_rate * 100.0
                        ));
                        ui.separator();
                        ui.monospace(format!("Mean Duration: {:.2}s", rep.mean_duration_s));
                        ui.separator();
                        ui.monospace(format!("Mean Score: {:.1}", rep.mean_score));
                    });
                    ui.add_space(4.0);
                    eg::ScrollArea::horizontal().show(ui, |ui| {
                        eg::Grid::new("batch_outcomes_table")
                            .striped(true)
                            .spacing([12.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("Seed");
                                ui.strong("Done");
                                ui.strong("Duration");
                                ui.strong("Max Loc Err");
                                ui.strong("Collision");
                                ui.strong("Score");
                                ui.strong("Note");
                                ui.end_row();
                                for o in &rep.outcomes {
                                    ui.monospace(format!("{:#x}", o.seed & 0xFFFF));
                                    ui.colored_label(
                                        if o.completed { p.green } else { p.red },
                                        if o.completed { "PASS" } else { "FAIL" },
                                    );
                                    ui.monospace(format!("{:.2}s", o.duration_s));
                                    ui.monospace(o.max_loc_error_mm.map_or_else(
                                        || "No estimate".into(),
                                        |mm| format!("{mm:.1} mm"),
                                    ));
                                    ui.monospace(format!("{:.2}s", o.collision_time_s));
                                    let score_str = o
                                        .score
                                        .as_ref()
                                        .map(|s| {
                                            format!(
                                                "R{} / B{} / S{}",
                                                s.red_score, s.blue_score, s.skills_score
                                            )
                                        })
                                        .unwrap_or_else(|| "—".into());
                                    ui.monospace(score_str);
                                    ui.label(
                                        o.completed_event
                                            .as_deref()
                                            .or(o.stop_reason.as_deref())
                                            .unwrap_or(""),
                                    );
                                    ui.end_row();
                                }
                            });
                    });
                }
                Err(err) => {
                    ui.colored_label(p.red, err);
                }
            }
        }
    }
}
