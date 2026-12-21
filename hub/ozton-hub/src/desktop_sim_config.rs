//! Robot simulation spec configuration, Onshape CAD/JSON import, placeholder templates,
//! and live `PhysicsParams` editor (`sim_robot.json`).

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
    thread,
};

use eframe::egui as eg;
use ozton_sim_core::{PhysicsParams, SimRobotSpec};
use ozton_sim_onshape::{
    import_assembly_json_with_robot_yaml, import_from_onshape, ImportReport, ImportResult,
    OnshapeConfig, OnshapeRef,
};

mod device_bindings;

use crate::{theme, theme::Palette};

pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    revision: u64,
    spec: Option<SimRobotSpec>,
    hardware: Option<ozton_robot::Robot>,
    has_saved_file: bool,
    onshape_url: String,
    fetch_rx: Option<mpsc::Receiver<Result<ImportResult, String>>>,
    last_report: Option<ImportReport>,
    status_msg: Option<(bool, String)>,
}

impl Default for SimConfigPanel {
    fn default() -> Self {
        Self {
            loaded_root: None,
            revision: 0,
            spec: None,
            hardware: None,
            has_saved_file: false,
            onshape_url: String::new(),
            fetch_rx: None,
            last_report: None,
            status_msg: None,
        }
    }
}

impl SimConfigPanel {
    pub fn ensure_loaded(&mut self, root: &Path) {
        if self.loaded_root.as_deref() == Some(root) {
            return;
        }
        self.reload(root);
    }

    pub fn robot_spec(&mut self, root: &Path) -> (Option<&SimRobotSpec>, u64) {
        self.ensure_loaded(root);
        (self.spec.as_ref(), self.revision)
    }

    pub fn reload(&mut self, root: &Path) {
        self.revision += 1;
        self.loaded_root = Some(root.to_path_buf());
        self.hardware = ozton_robot::Robot::read(&ozton_robot::source_path(root)).ok();
        self.has_saved_file = root.join("sim_robot.json").is_file();
        match SimRobotSpec::discover_cad(root) {
            Ok(spec) => {
                self.spec = Some(spec);
            }
            Err(e) => {
                self.status_msg = Some((
                    false,
                    format!("No CAD robot spec loaded ({e}); import an Onshape assembly below."),
                ));
                self.spec = None;
            }
        }
    }

    pub fn poll(&mut self, root: &Path) -> Option<SimRobotSpec> {
        let rx = self.fetch_rx.as_ref()?;
        match rx.try_recv() {
            Ok(Ok(res)) => {
                self.fetch_rx = None;
                return self.save_spec(root, res);
            }
            Ok(Err(err)) => {
                self.fetch_rx = None;
                self.status_msg = Some((false, err));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.fetch_rx = None;
                self.status_msg = Some((false, "Onshape fetch thread stopped unexpectedly".into()));
            }
            Err(mpsc::TryRecvError::Empty) => {}
        }
        None
    }

    fn save_spec(&mut self, root: &Path, res: ImportResult) -> Option<SimRobotSpec> {
        let out_path = root.join("sim_robot.json");
        match res.spec.write_json(&out_path) {
            Ok(()) => {
                self.revision += 1;
                self.has_saved_file = true;
                self.spec = Some(res.spec);
                self.last_report = Some(res.report);
                self.status_msg = Some((true, format!("Saved {}", out_path.display())));
                self.spec.clone()
            }
            Err(e) => {
                self.status_msg = Some((false, format!("Failed to write sim_robot.json: {e}")));
                None
            }
        }
    }

    /// Render the "Simulation & Onshape CAD" section. Returns `Some((spec, hot_push))`
    /// when `sim_robot.json` was updated or the user requested a push to running simulations.
    pub fn ui(
        &mut self,
        ui: &mut eg::Ui,
        root: &Path,
        sim_running: bool,
    ) -> Option<(SimRobotSpec, bool)> {
        self.ensure_loaded(root);
        let mut updated: Option<(SimRobotSpec, bool)> = None;

        let p = Palette::from_ui(ui);
        ui.separator();
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Simulation & Onshape CAD");
            ui.label(
                eg::RichText::new(if self.has_saved_file {
                    "Using project sim_robot.json for 3D physics & mechanisms."
                } else {
                    "Import a CAD assembly to configure simulation."
                })
                .small()
                .color(p.dim),
            );

            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }

            ui.add_space(4.0);
            theme::eyebrow(ui, "ONSHAPE IMPORT & TEMPLATES");
            ui.horizontal_wrapped(|ui| {
                if ui.button("Import Onshape Assembly JSON…").clicked() {
                    if let Some(json_path) = rfd::FileDialog::new()
                        .add_filter("Onshape Assembly JSON", &["json"])
                        .pick_file()
                    {
                        let ry_path = ozton_robot::source_path(root);
                        let ry = ry_path.is_file().then_some(ry_path.as_path());
                        match import_assembly_json_with_robot_yaml(&json_path, ry, None) {
                            Ok(res) => {
                                updated = self.save_spec(root, res).map(|spec| (spec, sim_running));
                            }
                            Err(e) => {
                                self.status_msg =
                                    Some((false, format!("Onshape JSON import failed: {e}")));
                            }
                        }
                    }
                }
                if ui.button("Reload sim_robot.json").clicked() {
                    self.reload(root);
                    self.status_msg = Some((true, "Reloaded simulation spec".into()));
                }
            });

            ui.horizontal(|ui| {
                ui.label("Onshape URL");
                ui.add(
                    eg::TextEdit::singleline(&mut self.onshape_url)
                        .hint_text("https://cad.onshape.com/documents/.../w/.../e/...")
                        .desired_width((ui.available_width() - 165.0).max(120.0)),
                );
                let busy = self.fetch_rx.is_some();
                if ui
                    .add_enabled(
                        !busy && !self.onshape_url.trim().is_empty(),
                        eg::Button::new("Fetch from Onshape API"),
                    )
                    .clicked()
                {
                    match (
                        OnshapeRef::parse_url(&self.onshape_url),
                        OnshapeConfig::from_env(),
                    ) {
                        (Ok(r), Ok(cfg)) => {
                            let ry_path = ozton_robot::source_path(root);
                            let ry = ry_path.is_file().then_some(ry_path);
                            let out_dir = root.join("cad");
                            let (tx, rx) = mpsc::channel();
                            self.fetch_rx = Some(rx);
                            self.status_msg = Some((true, "Fetching Onshape assembly & GLB…".into()));
                            thread::spawn(move || {
                                let res = import_from_onshape(
                                    &cfg,
                                    &r,
                                    ry.as_deref(),
                                    Some(&out_dir),
                                )
                                .map_err(|e| format!("Onshape API import failed: {e}"));
                                let _ = tx.send(res);
                            });
                        }
                        (Err(e), _) => {
                            self.status_msg = Some((false, format!("Invalid Onshape URL: {e}")));
                        }
                        (_, Err(e)) => {
                            self.status_msg = Some((
                                false,
                                format!("Set ONSHAPE_ACCESS_KEY & ONSHAPE_SECRET_KEY: {e}"),
                            ));
                        }
                    }
                }
                if busy {
                    ui.spinner();
                }
            });

            if self.spec.is_none() {
                ui.colored_label(
                    p.dim,
                    "Simulator requires a CAD-imported robot (sim_robot.json). Import an Onshape assembly JSON or URL above.",
                );
            }

            if let Some(rep) = &self.last_report {
                ui.add_space(4.0);
                theme::eyebrow(ui, "IMPORT REPORT");
                eg::Grid::new("onshape_import_report")
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Robot");
                        ui.strong(&rep.robot_name);
                        ui.end_row();
                        ui.label("Rigid Bodies / Joints");
                        ui.monospace(format!("{} bodies · {} joints", rep.rigid_bodies, rep.joints));
                        ui.end_row();
                        ui.label("Recognized VEX Parts");
                        ui.monospace(format!(
                            "{} motors · {} wheels · {} sensors · {} pneumatics",
                            rep.recognized_motors,
                            rep.recognized_wheels,
                            rep.recognized_sensors,
                            rep.recognized_pneumatics
                        ));
                        ui.end_row();
                        ui.label("Transmissions");
                        ui.monospace(format!("{} inferred", rep.inferred_transmissions));
                        ui.end_row();
                    });
                for w in &rep.warnings {
                    ui.colored_label(p.yellow, format!("⚠ {w}"));
                }
            }

            if let Some(spec) = &mut self.spec {
                if let Some(hardware) = &self.hardware {
                    device_bindings::show(ui, spec, hardware);
                }
                ui.separator();
                theme::eyebrow(ui, "PHYSICS PARAMETERS (sim_robot.json)");
                let mut edited = false;
                eg::Grid::new("physics_params_grid")
                    .spacing([12.0, 5.0])
                    .show(ui, |ui| {
                        edited |= param_row(ui, "Mass", &mut spec.physics.mass_kg, 0.05, 0.5..=30.0, " kg", 3);
                        edited |= param_row(ui, "Longitudinal Grip (mu_long_peak)", &mut spec.physics.mu_long_peak, 0.01, 0.1..=2.0, "", 3);
                        edited |= param_row(ui, "Omni Lateral Scrub (mu_lat_omni)", &mut spec.physics.mu_lat_omni, 0.01, 0.05..=1.5, "", 3);
                        edited |= param_row(ui, "Rolling Resistance (c_rr)", &mut spec.physics.rolling_resistance_coeff, 0.005, 0.0..=0.40, "", 3);
                        edited |= param_row(ui, "Linear Viscous Drag", &mut spec.physics.viscous_lin_drag, 0.05, 0.0..=25.0, " N/(m/s)", 3);
                        edited |= param_row(ui, "Transmission Efficiency", &mut spec.physics.transmission_efficiency, 0.01, 0.2..=1.0, "", 3);
                        edited |= param_row(ui, "Bearing Stiction", &mut spec.physics.bearing_stiction_nm, 0.005, 0.0..=0.5, " N·m", 3);
                        edited |= param_row(ui, "Motor Torque Scale", &mut spec.physics.motor_torque_scale, 0.01, 0.2..=2.0, "x", 3);
                        edited |= param_row(ui, "IMU Gyro Noise", &mut spec.physics.imu_gyro_noise_dps, 0.01, 0.0..=5.0, " °/s", 3);
                        edited |= param_row(ui, "Distance Sensor Noise", &mut spec.physics.distance_noise_m, 0.001, 0.0..=0.25, " m", 4);
                        edited |= param_row(ui, "Pneumatic Tank Pressure", &mut spec.pneumatics.initial_pressure_psi, 1.0, 0.0..=120.0, " PSI", 1);
                    });

                let _ = edited;
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if theme::primary(ui, "Save sim_robot.json").clicked() {
                        let out_path = root.join("sim_robot.json");
                        let checked = match &self.hardware {
                            Some(hardware) => spec.clone().with_project_devices(hardware).map(|_| ()),
                            None if spec.device_bindings.is_empty() => Ok(()),
                            None => Err(ozton_sim_core::SpecError::Validation(
                                "Load a valid robot.yaml to save CAD device bindings".into(),
                            )),
                        };
                        match checked.and_then(|_| spec.write_json(&out_path)) {
                            Ok(()) => {
                                self.has_saved_file = true;
                                self.status_msg =
                                    Some((true, format!("Saved {}", out_path.display())));
                                updated = Some((spec.clone(), sim_running));
                            }
                            Err(e) => {
                                self.status_msg = Some((false, format!("Save failed: {e}")));
                            }
                        }
                    }
                    if ui
                        .add_enabled(sim_running, eg::Button::new("Apply Params to Running Sims"))
                        .on_hover_text("Send project physics parameters to all running simulations")
                        .clicked()
                    {
                        updated = Some((spec.clone(), true));
                        self.status_msg =
                            Some((true, "Sent parameters to running simulations".into()));
                    }
                    if ui.button("Reset Physics Defaults").clicked() {
                        spec.physics = PhysicsParams::default();
                        self.status_msg = Some((true, "Reset PhysicsParams to defaults (unsaved)".into()));
                    }
                });
            }
        });

        updated
    }
}

fn param_row(
    ui: &mut eg::Ui,
    label: &str,
    val: &mut f64,
    speed: f64,
    range: std::ops::RangeInclusive<f64>,
    suffix: &str,
    decimals: usize,
) -> bool {
    ui.label(label);
    let resp = ui.add(
        eg::DragValue::new(val)
            .speed(speed)
            .range(range)
            .suffix(suffix)
            .fixed_decimals(decimals),
    );
    ui.end_row();
    resp.changed()
}
