use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::ErrorKind,
    path::Path,
};

use ozton_robot::{DeviceKind, Robot};
use serde::Deserialize;

use super::{
    Attachment, BUNDLE_SCHEMA_VERSION, BundleManifest, CadHardware, CadOverrides,
    HardwareComponent, RobotCadBundle, SpecError,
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
        project_root: Option<&Path>,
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
        let yaml = project_root
            .map(ozton_robot::source_path)
            .filter(|path| path.is_file());
        let robot = yaml.as_deref().map(Robot::read).transpose()?;
        if let Some(robot) = robot {
            bundle.import_legacy_hardware(robot, overrides.device_bindings)?;
        } else if !overrides.device_bindings.is_empty() {
            return Err(SpecError::Validation(
                "v1 CAD wiring requires the original project robot.yaml for migration".into(),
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

    #[doc(hidden)]
    pub fn import_legacy_hardware(
        &mut self,
        mut robot: Robot,
        bindings: BTreeMap<String, String>,
    ) -> Result<(), SpecError> {
        robot.validate()?;
        self.manifest.name = robot.name;
        self.hardware.geometry = Some(robot.geometry);
        self.hardware.wiring = robot.wiring;
        let mut fields = self
            .hardware
            .wiring
            .as_mut()
            .map(|w| std::mem::take(&mut w.devices))
            .unwrap_or_default();
        let mut used = BTreeSet::new();
        for (id, name) in bindings {
            let mut device = robot.devices.remove(&name).ok_or_else(|| {
                SpecError::Validation(format!("old binding for CAD component '{id}' references missing or already bound device '{name}'"))
            })?;
            if device.label.is_none() {
                device.label = Some(device.display_label(&name));
            }
            if let Some(wiring) = &mut self.hardware.wiring
                && let Some(field) = fields.remove(&name)
            {
                wiring.devices.insert(id.clone(), field);
            }
            used.insert(id.clone());
            self.hardware
                .components
                .insert(id, HardwareComponent::from_device(Attachment::Cad, device));
        }
        let chassis = self.constraints.chassis_id().map(str::to_owned);
        for (name, mut device) in robot.devices {
            let attachment = match (device.kind, &chassis) {
                (DeviceKind::Motor | DeviceKind::Rotation, _) | (_, None) => Attachment::Unmodeled,
                (_, Some(body)) => Attachment::Surveyed {
                    body: body.clone(),
                    joint: None,
                },
            };
            if device.label.is_none() {
                device.label = Some(device.display_label(&name));
            }
            let id = format!("surveyed:{name}");
            if let Some(wiring) = &mut self.hardware.wiring
                && let Some(field) = fields.remove(&name)
            {
                wiring.devices.insert(id.clone(), field);
            }
            if !used.insert(id.clone()) {
                return Err(SpecError::Validation(format!(
                    "duplicate migrated component ID '{id}'"
                )));
            }
            self.hardware
                .components
                .insert(id, HardwareComponent::from_device(attachment, device));
        }
        Ok(())
    }
}
