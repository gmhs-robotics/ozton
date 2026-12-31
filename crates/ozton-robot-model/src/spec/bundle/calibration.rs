use std::path::Path;

use ozton_robot::calibration::Calibration;

use super::{RobotCadBundle, SpecError};
use crate::{SensorKind, SimRobotSpec};

impl RobotCadBundle {
    /// Overlay measured values on the compiled spec only. CAD stays editable and
    /// a newly loaded profile cannot accumulate multipliers from earlier runs.
    pub fn compile_for_project(&self, root: &Path) -> Result<SimRobotSpec, SpecError> {
        let mut spec = self.compile()?;
        if let Some(profile) = Calibration::read(root)? {
            profile.check_hardware(&self.description())?;
            spec.apply_calibration(&profile)?;
        }
        Ok(spec)
    }
}

impl SimRobotSpec {
    pub fn apply_calibration(&mut self, calibration: &Calibration) -> Result<(), SpecError> {
        calibration.validate()?;
        if let Some(scale) = calibration.tire_grip_scale {
            self.physics.tire_grip_scale = scale;
        }
        if let Some(scale) = calibration.omni_lateral_scale {
            self.physics.omni_lateral_scale = scale;
        }
        for (id, &damping) in &calibration.joint_damping_nm_s_rad {
            let joint = self.joints.iter_mut().find(|joint| joint.id == *id)
                .ok_or_else(|| SpecError::Validation(format!("Calibration refers to missing joint {id}. Clear or refit the project calibration.")))?;
            joint.damping = damping;
            self.components
                .joint_damping_nm_s_rad
                .insert(id.clone(), damping);
        }
        if let Some(resistance) = calibration.battery_resistance_ohm {
            self.battery
                .get_or_insert_default()
                .model
                .internal_resistance_ohm = resistance;
        }
        for motor in &self.motors {
            let Some(fit) = calibration.motors.get(&motor.port) else {
                continue;
            };
            let profile = self.components.motors.entry(motor.id.clone()).or_default();
            if let Some(response) = fit.velocity_response_s {
                profile.velocity_response_s = Some(response);
            }
            let armature = motor.gearset.armature_resistance_ohm();
            if let Some(e) = fit.electrical {
                profile.speed_scale = motor.gearset.nominal_emf_v_per_rpm()
                    / (e.emf_v_per_rpm * self.physics.motor_speed_scale);
                profile.series_resistance_ohm = e.resistance_ohm - armature;
                profile.smart_cable_m = None;
            }
            // At zero speed there is no back EMF. The bidirectional fit
            // separates kS from the signed constant load (e.g. gravity).
            if let Some(ff) = fit.feedforward {
                profile.friction_current_a =
                    Some(ff.ks_v / (armature + profile.path_resistance_ohm()));
            }
        }
        for sensor in &self.sensors {
            match sensor.kind {
                SensorKind::Distance => {
                    if let Some(range) = calibration.ranges.get(&sensor.port) {
                        // The ray model scales the one-metre noise by distance.
                        self.components
                            .distances
                            .entry(sensor.id.clone())
                            .or_default()
                            .noise_m = Some(range.sigma_m / range.reference_m);
                    }
                }
                SensorKind::Imu => {
                    if let Some(sigma) = calibration.gyro_sigma_rad_s.get(&sensor.port) {
                        self.components
                            .imus
                            .entry(sensor.id.clone())
                            .or_default()
                            .noise_dps = Some(sigma.to_degrees());
                    }
                }
                _ => {}
            }
        }
        self.validate()
    }
}
