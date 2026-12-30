use std::{collections::BTreeMap, fs, io::ErrorKind, path::Path};

use ozton_robot::DeviceKind;
use serde::Deserialize;

use super::{
    BUNDLE_SCHEMA_VERSION, BundleManifest, CadHardware, CadOverrides, HardwareComponent,
    RobotCadBundle, SpecError,
};
use crate::{MotorOverride, motor::MotorGearset};

#[derive(Default, Deserialize)]
struct LegacyOverrides {
    #[serde(flatten)]
    configuration: CadOverrides,
    #[serde(default)]
    device_bindings: BTreeMap<String, String>,
    #[serde(default)]
    motor_assignments: BTreeMap<String, LegacyMotorOverride>,
}

#[derive(Deserialize)]
struct LegacyMotorOverride {
    #[serde(flatten)]
    mechanical: MotorOverride,
    gearset: Option<MotorGearset>,
}

impl RobotCadBundle {
    /// Import older split files in memory. Saving writes a self-contained v2 model.
    pub(super) fn migrate_v1(
        directory: &Path,
        mut manifest: BundleManifest,
    ) -> Result<Self, SpecError> {
        let constraints_path = directory.join("constraints.json");
        let constraints =
            serde_json::from_slice(&fs::read(&constraints_path).map_err(|source| {
                SpecError::Io {
                    path: constraints_path,
                    source,
                }
            })?)?;
        let overrides_path = directory.join("overrides.json");
        let overrides: LegacyOverrides = match fs::read(&overrides_path) {
            Ok(bytes) => serde_json::from_slice(&bytes)?,
            Err(error) if error.kind() == ErrorKind::NotFound => LegacyOverrides::default(),
            Err(source) => {
                return Err(SpecError::Io {
                    path: overrides_path,
                    source,
                });
            }
        };
        manifest.schema_version = BUNDLE_SCHEMA_VERSION;
        let mut bundle = Self {
            manifest,
            constraints,
            overrides: overrides.configuration,
            hardware: CadHardware::default(),
            groups: BTreeMap::new(),
            bundle_dir: directory.to_owned(),
        };
        if !overrides.device_bindings.is_empty() {
            return Err(SpecError::Validation(
                "Upgrade v1 CAD wiring to a self-contained bundle with an older Hub release".into(),
            ));
        }
        for (id, old) in overrides.motor_assignments {
            if let Some(gearset) = old.gearset
                && bundle.constraints.component_kind(&id) == Some(DeviceKind::Motor)
            {
                let part = bundle
                    .hardware
                    .components
                    .entry(id.clone())
                    .or_insert_with(|| HardwareComponent::unwired_cad(DeviceKind::Motor, None));
                part.gearset.get_or_insert(gearset.robot_kind());
            }
            if old.mechanical != MotorOverride::default() {
                bundle
                    .overrides
                    .motor_assignments
                    .insert(id, old.mechanical);
            }
        }
        Ok(bundle)
    }
}
