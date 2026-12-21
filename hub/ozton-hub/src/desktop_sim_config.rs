//! Robot simulation spec configuration, Onshape CAD/JSON import, placeholder templates,
//! and live `PhysicsParams` editor (`sim_robot.json`).

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use eframe::egui as eg;
use ozton_sim_core::{PhysicsParams, SimRobotSpec};
use ozton_sim_onshape::{ImportReport, PreparedImport};

mod device_bindings;
mod imports;

use crate::{desktop_journal, theme, theme::Palette};

pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    revision: u64,
    spec: Option<SimRobotSpec>,
    hardware: Option<ozton_robot::Robot>,
    has_saved_file: bool,
    onshape_url: String,
    import_rx: Option<mpsc::Receiver<Result<PreparedImport, String>>>,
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
            import_rx: None,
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
        if self.import_rx.take().is_some() {
            self.status_msg = Some((false, "CAD import canceled because the project configuration reloaded".into()));
        }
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
        if self.loaded_root.as_deref() != Some(root) {
            self.import_rx = None;
            return None;
        }
        let result = self.import_rx.as_ref()?.try_recv();
        let prepared = match result {
            Err(mpsc::TryRecvError::Empty) => return None,
            Err(mpsc::TryRecvError::Disconnected) => Err("CAD import stopped unexpectedly".into()),
            Ok(prepared) => prepared,
        };
        self.import_rx = None;
        let path = root.join("sim_robot.json");
        match prepared.and_then(|import| import.save(&path).map_err(|error| error.to_string())) {
            Ok(result) => {
                self.revision += 1;
                self.has_saved_file = true;
                for warning in &result.report.warnings {
                    desktop_journal::event("WARN", "cad_import", warning);
                }
                let message = format!("Saved {}", path.display());
                desktop_journal::event("INFO", "cad_import", &message);
                self.spec = Some(result.spec);
                self.last_report = Some(result.report);
                self.status_msg = Some((true, message));
                self.spec.clone()
            }
            Err(error) => {
                let message = format!("CAD import failed. {error}");
                desktop_journal::event("ERROR", "cad_import", &message);
                self.status_msg = Some((false, message));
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
            theme::eyebrow(ui, "ONSHAPE IMPORT");
            self.import_ui(ui, root);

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
                    if ui
                        .add_enabled_ui(self.import_rx.is_none(), |ui| theme::primary(ui, "Save sim_robot.json"))
                        .inner
                        .clicked()
                    {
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
