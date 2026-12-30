use super::RobotCadBundle;

impl RobotCadBundle {
    /// Preview the exact firmware projection of this revision without saving or
    /// serializing mesh, mass, collider or display data.
    pub fn differential_hardware(
        &self,
        profile: ozton_robot::calibration::Calibration,
    ) -> Result<ozton_robot::ozcad::DifferentialHardware, ozton_robot::DescriptionError> {
        ozton_robot::ozcad::DifferentialHardware::preview(self.firmware_document(), profile)
    }

    pub fn firmware_hardware(
        &self,
        profile: ozton_robot::calibration::Calibration,
    ) -> Result<ozton_robot::ozcad::FirmwareHardware, ozton_robot::DescriptionError> {
        ozton_robot::ozcad::FirmwareHardware::preview(self.firmware_document(), profile)
    }

    fn firmware_document(&self) -> serde_json::Value {
        let cad = &self.constraints;
        let settings = &self.overrides;
        serde_json::json!({
            "schema_version": self.manifest.schema_version,
            "name": self.manifest.name,
            "hardware": self.hardware,
            "constraints": {
                "default_drivetrain_origin": cad.default_drivetrain_origin,
                "cad_bounds_min_onshape_m": cad.cad_bounds_min_onshape_m,
                "cad_bounds_max_onshape_m": cad.cad_bounds_max_onshape_m,
                "wheel_contact_z_onshape_m": cad.wheel_contact_z_onshape_m,
                "wheels": cad.wheels,
                "joints": cad.joints,
                "motors": cad.motors,
                "sensors": cad.sensors,
                "gear_relations": cad.gear_relations,
            },
            "configuration": {
                "drive_wheels": settings.drive_wheels,
                "drivetrain_origin": settings.drivetrain_origin,
                "motor_assignments": settings.motor_assignments,
                "sensor_overrides": settings.sensor_overrides,
                "gear_relations": settings.gear_relations,
                "components": {"chains": settings.components.chains},
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use std::{fs, path::Path};

    use ozton_robot::ozcad::{DriveMode, FirmwareHardware, OZCAD_MODEL_FILE};

    use super::*;

    #[test]
    fn hub_edits_round_trip_to_firmware() {
        let sample = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
        let mut bundle = RobotCadBundle::load_from_dir(&sample, None).unwrap();
        assert_eq!(bundle.hardware.drivetrain.mode, DriveMode::Auto);
        let default = bundle.differential_hardware(Default::default()).unwrap();
        assert_eq!(default.sensors[0].port(), 10);
        assert!(default.motor_balance);
        let imu = bundle
            .hardware
            .components
            .iter()
            .find(|(_, c)| c.smart_port == Some(10))
            .unwrap()
            .0
            .clone();
        let setup = &mut bundle.hardware.drivetrain;
        setup.mode = DriveMode::Differential;
        setup.motor_balance = false;
        setup.excluded_sensors.insert(imu.clone());
        let preview = bundle.differential_hardware(Default::default()).unwrap();
        assert!(preview.sensors.is_empty());

        let root = tempfile::tempdir().unwrap();
        let mesh = bundle.meshes_path();
        bundle.bundle_dir = root.path().join("robot.ozcad");
        fs::create_dir(&bundle.bundle_dir).unwrap();
        fs::copy(mesh, bundle.meshes_path()).unwrap();
        bundle.save().unwrap();
        let loaded = RobotCadBundle::load_from_dir(&bundle.bundle_dir, None).unwrap();
        assert_eq!(loaded.hardware.drivetrain, bundle.hardware.drivetrain);
        let file = bundle.bundle_dir.join(OZCAD_MODEL_FILE);
        let FirmwareHardware::Differential(actual) =
            FirmwareHardware::read(root.path(), &file).unwrap()
        else {
            panic!("required drive missing")
        };
        assert!(!actual.motor_balance);
        assert_eq!(actual.left, preview.left);
        assert_eq!(actual.right, preview.right);
        assert_eq!(actual.sensors, preview.sensors);
        assert_eq!(actual.track_width_m, preview.track_width_m);
        assert_eq!(actual.wheel_diameter_m, preview.wheel_diameter_m);
        assert!(actual.robot.devices.contains_key(&imu));
    }
}
