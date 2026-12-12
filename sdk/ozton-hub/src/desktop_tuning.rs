//! Interactive tuning uses the shared numerical engine; it never deploys gains.
use std::{fs::File, io::BufReader, path::PathBuf};

use egui_macroquad::egui as eg;
use ozton_analysis::{calibration, coast_fit, csv, description, drivetrain_fit, tuning};
use serde_json::{json, Value};

use crate::log::Session;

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
}

impl Default for Tuning {
    fn default() -> Self {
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
        root: Option<&std::path::Path>,
    ) {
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
    }
}
