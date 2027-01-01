//! Resolve one differential assembly for both host path planning and firmware.
//! Neither consumer owns a separate set of wheel or motor measurements.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

use serde::{Deserialize, Deserializer};

use super::{Attachment, Bounds, CadHardware, Configuration, FirmwareModel};
use crate::{
    DescriptionError, DeviceKind, MotorKind, Robot, calibration::Calibration, shafts::ShaftGraph,
};

fn invalid(message: impl Into<String>) -> DescriptionError {
    DescriptionError::Validation(format!("differential drivetrain: {}", message.into()))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveMotor {
    pub port: u8,
    pub wheel_turns_per_motor_turn: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingSensor {
    Imu(u8),
    Wheel { port: u8, diameter_m: f64 },
    Range(u8),
}

impl TrackingSensor {
    pub fn port(self) -> u8 {
        match self {
            Self::Imu(port) | Self::Wheel { port, .. } | Self::Range(port) => port,
        }
    }
}

pub struct DifferentialHardware {
    pub name: String,
    pub robot: Robot,
    pub motor_balance: bool,
    pub calibration: Calibration,
    pub track_width_m: f64,
    pub wheel_diameter_m: f64,
    pub left: Vec<DriveMotor>,
    pub right: Vec<DriveMotor>,
    pub sensors: Vec<TrackingSensor>,
    pub drive_wheels: BTreeSet<Vec<String>>,
}

impl DifferentialHardware {
    /// Read Hub's wheel selection, wiring, effective mates and measured corrections.
    pub fn read(project: &Path, bundle: &Path) -> Result<Self, DescriptionError> {
        let path = project.join(bundle);
        let doc = FirmwareModel::read(&path)?;
        Self::resolve(&doc, Calibration::from_document(&path)?.unwrap_or_default())
    }

    /// Resolve an unsaved Hub model through the same projection as firmware.
    pub fn preview(
        document: serde_json::Value,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        Self::resolve(&serde_json::from_value(document)?, profile)
    }

    pub(super) fn resolve(
        doc: &FirmwareModel,
        calibration: Calibration,
    ) -> Result<Self, DescriptionError> {
        let robot = doc.robot()?;
        calibration.check_hardware(&robot)?;
        let setup = doc
            .hardware
            .drivetrain
            .as_ref()
            .ok_or_else(|| invalid("create a drivetrain in Hub"))?;
        let mut members = BTreeSet::new();
        for id in setup.members() {
            if !members.insert(id) {
                return Err(invalid(format!("duplicate assignment '{id}'")));
            }
            if !robot.devices.contains_key(id) {
                return Err(invalid(format!("missing or unwired component '{id}'")));
            }
        }
        let cad = doc
            .constraints
            .as_ref()
            .ok_or_else(|| invalid("CAD constraints required"))?;
        let transmission = Transmission::new(&cad.mechanism, &doc.configuration.assignments)?;
        let wheels = Wheels::resolve(cad, &doc.configuration, &transmission)?;
        let mut sides = [vec![], vec![]];
        for (side, ids) in [&setup.left, &setup.right].into_iter().enumerate() {
            for id in ids {
                let part = &doc.hardware.components[id];
                if part.kind != DeviceKind::Motor {
                    return Err(invalid(format!("'{id}' is not a motor")));
                }
                let port = robot.devices[id].port;
                let shaft = transmission
                    .part(id, true, &part.attachment)?
                    .ok_or_else(|| invalid(format!("motor on port {port} needs a joint")))?;
                let Some(&(actual, turns)) = wheels.drive.get(&shaft.group) else {
                    return Err(invalid(format!(
                        "motor on port {port} is not connected to a selected wheel"
                    )));
                };
                if actual != side {
                    return Err(invalid(format!(
                        "motor on port {port} is on the opposite side"
                    )));
                }
                let ratio = (turns / shaft.ratio).abs();
                if !ratio.is_finite() || ratio <= 0. {
                    return Err(invalid(format!("invalid motor ratio on port {port}")));
                }
                sides[side].push(DriveMotor {
                    port,
                    wheel_turns_per_motor_turn: ratio,
                });
            }
        }
        for side in &mut sides {
            if side.is_empty() {
                return Err(invalid(
                    "both sides need motors connected to the selected drive wheels in Hub",
                ));
            }
            // Keep like cartridges together and the gearing paired with its port.
            side.sort_by_key(|m| {
                (
                    robot
                        .devices
                        .values()
                        .any(|d| d.port == m.port && d.gearset == Some(MotorKind::Exp)),
                    m.port,
                )
            });
        }
        let sensors = resolve_sensors(&doc.hardware, cad, &transmission, &setup.tracking, &wheels)?;
        let [left, right] = sides;
        let drive = Self {
            name: setup.name.clone(),
            robot,
            motor_balance: setup.motor_balance,
            track_width_m: wheels.width,
            wheel_diameter_m: wheels.diameter,
            left,
            right,
            sensors,
            drive_wheels: wheels.occurrences,
            calibration,
        };
        drive.robot.hardware(Some(&drive))?;
        Ok(drive)
    }
}

#[derive(Deserialize, Default)]
#[serde(default)]
pub(super) struct Mechanism {
    joints: Vec<Joint>,
    gear_relations: Vec<Relation>,
    motors: Vec<MountedPart>,
    sensors: Vec<MountedPart>,
}

#[derive(Deserialize)]
struct Joint {
    id: String,
    child_body: String,
}

#[derive(Deserialize)]
struct Relation {
    id: String,
    joint_a: String,
    joint_b: String,
    ratio_b_per_a: f64,
    reverse_direction: bool,
}

#[derive(Deserialize)]
struct MountedPart {
    id: String,
    auto_revolute_joint_id: Option<String>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
pub(super) struct Assignments {
    motor_assignments: BTreeMap<String, Assignment>,
    sensor_overrides: BTreeMap<String, Assignment>,
    gear_relations: BTreeMap<String, RatioOverride>,
    components: Components,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Components {
    chains: BTreeMap<String, serde::de::IgnoredAny>,
}

#[derive(Deserialize)]
struct Assignment {
    #[serde(default, deserialize_with = "explicit_joint")]
    joint_id: Option<Option<String>>,
}

// A missing field follows CAD. A JSON null explicitly detaches the part.
fn explicit_joint<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Option<String>>, D::Error> {
    Option::deserialize(d).map(Some)
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct RatioOverride {
    ratio_b_per_a: Option<f64>,
    reverse_direction: Option<bool>,
    disabled: bool,
}

#[derive(Clone, Copy)]
struct Shaft {
    group: usize,
    ratio: f64,
}

struct Transmission<'a> {
    mechanism: &'a Mechanism,
    assignments: &'a Assignments,
    shafts: BTreeMap<&'a str, Shaft>,
}

impl<'a> Transmission<'a> {
    fn new(m: &'a Mechanism, a: &'a Assignments) -> Result<Self, DescriptionError> {
        let mut graph = ShaftGraph::new(m.joints.len());
        let indices: BTreeMap<_, _> = m
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.as_str(), i))
            .collect();
        if indices.len() != m.joints.len() {
            return Err(invalid("duplicate CAD joint"));
        }
        for r in &m.gear_relations {
            let change = a.gear_relations.get(&r.id);
            if change.is_some_and(|c| c.disabled) {
                continue;
            }
            let speed = change
                .and_then(|c| c.ratio_b_per_a)
                .unwrap_or(r.ratio_b_per_a);
            let same = a.components.chains.contains_key(&r.id)
                || change
                    .and_then(|c| c.reverse_direction)
                    .unwrap_or(r.reverse_direction);
            let [Some(&i), Some(&j)] = [&r.joint_a, &r.joint_b].map(|id| indices.get(id.as_str()))
            else {
                return Err(invalid(format!("unknown joint on gear relation {}", r.id)));
            };
            let ratio = crate::shafts::signed_ratio(speed, same)
                .ok_or_else(|| invalid(format!("invalid ratio on gear relation {}", r.id)))?;
            graph.connect(i, j, ratio, 1.);
        }
        let mut shafts = BTreeMap::new();
        for (group, members) in graph
            .groups()
            .ok_or_else(|| invalid("inconsistent gear ratios in CAD"))?
            .into_iter()
            .enumerate()
        {
            for member in members {
                shafts.insert(
                    m.joints[member.index].id.as_str(),
                    Shaft {
                        group,
                        ratio: member.ratio,
                    },
                );
            }
        }
        Ok(Self {
            mechanism: m,
            assignments: a,
            shafts,
        })
    }

    fn wheel(&self, body: &str) -> Option<Shaft> {
        let mut joints = self
            .mechanism
            .joints
            .iter()
            .filter(|j| j.child_body == body);
        let joint = joints.next()?;
        if joints.next().is_some() {
            return None;
        }
        self.shafts.get(joint.id.as_str()).copied()
    }

    fn part(
        &self,
        id: &str,
        motor: bool,
        attachment: &Attachment,
    ) -> Result<Option<Shaft>, DescriptionError> {
        let (overrides, parts) = if motor {
            (&self.assignments.motor_assignments, &self.mechanism.motors)
        } else {
            (&self.assignments.sensor_overrides, &self.mechanism.sensors)
        };
        let joint = match attachment {
            Attachment::Unmodeled => None,
            Attachment::Surveyed { joint, .. } => joint.as_deref(),
            Attachment::Cad => match overrides.get(id).and_then(|a| a.joint_id.as_ref()) {
                Some(joint) => joint.as_deref(),
                None => parts
                    .iter()
                    .find(|p| p.id == id)
                    .and_then(|p| p.auto_revolute_joint_id.as_deref()),
            },
        };
        joint
            .map(|j| {
                self.shafts
                    .get(j)
                    .copied()
                    .ok_or_else(|| invalid(format!("missing joint {j} for {id}")))
            })
            .transpose()
    }
}

struct Wheels {
    occurrences: BTreeSet<Vec<String>>,
    width: f64,
    diameter: f64,
    drive: BTreeMap<usize, (usize, f64)>,
}

// Ignore numerical roundoff in imported instances of the same part.
fn consistent(value: &mut Option<f64>, next: f64) -> bool {
    let original = *value.get_or_insert(next);
    (original - next).abs() <= 1e-8 * original.abs().max(next.abs())
}

impl Wheels {
    fn resolve(
        cad: &Bounds,
        config: &Configuration,
        transmission: &Transmission<'_>,
    ) -> Result<Self, DescriptionError> {
        let frame = cad.frame(config);
        let mut centers = [None, None];
        let mut diameter = None;
        let mut drive = BTreeMap::new();
        let mut occurrences = BTreeSet::new();
        for w in &cad.wheels {
            let selected = config
                .drive_wheels
                .as_ref()
                .is_some_and(|paths| paths.contains(&w.occurrence));
            if !selected {
                continue;
            }
            let Some(shaft) = transmission.wheel(&w.body_id) else {
                return Err(invalid(format!(
                    "selected wheel {} needs one revolute joint",
                    w.body_id
                )));
            };
            occurrences.insert(w.occurrence.clone());
            let x = frame.point(w.center_onshape_m)[0];
            let (s, c) = frame.yaw_in_onshape_rad.sin_cos();
            let alignment = w.spin_axis_onshape[0] * c + w.spin_axis_onshape[1] * s;
            if alignment.abs() < 1. - 1e-6 || x == 0. || !x.is_finite() {
                return Err(invalid(
                    "select left and right wheels aligned with the drivetrain axle in Hub",
                ));
            }
            let side = usize::from(x > 0.);
            if !consistent(&mut centers[side], x) {
                return Err(invalid(
                    "drive wheels on one side have different centerlines",
                ));
            }
            if w.radius_m <= 0. || !consistent(&mut diameter, 2. * w.radius_m) {
                return Err(invalid(
                    "selected wheels need one positive rolling diameter",
                ));
            }
            let turns = shaft.ratio * alignment.signum();
            if let Some((prior, ratio)) = drive.insert(shaft.group, (side, turns))
                && (prior != side || !consistent(&mut Some(ratio), turns))
            {
                return Err(invalid("a shaft links incompatible drive wheels"));
            }
        }
        if config
            .drive_wheels
            .as_ref()
            .is_some_and(|paths| paths.len() != occurrences.len())
        {
            return Err(invalid(
                "the Hub wheel selection contains missing occurrences",
            ));
        }
        let ([Some(left), Some(right)], Some(diameter)) = (centers, diameter) else {
            return Err(invalid(
                "select drive wheels on both sides of the drivetrain origin in Hub",
            ));
        };
        Ok(Self {
            occurrences,
            width: right - left,
            diameter,
            drive,
        })
    }

    fn tracking_diameter(
        &self,
        cad: &Bounds,
        transmission: &Transmission<'_>,
        sensor: Shaft,
    ) -> Result<Option<f64>, DescriptionError> {
        if self.drive.contains_key(&sensor.group) {
            return Ok(None);
        }
        let mut effective = None;
        for w in &cad.wheels {
            if let Some(wheel) = transmission.wheel(&w.body_id)
                && wheel.group == sensor.group
            {
                let diameter = 2. * w.radius_m * (wheel.ratio / sensor.ratio).abs();
                if diameter <= 0. || !consistent(&mut effective, diameter) {
                    return Err(invalid(
                        "ambiguous wheel travel for a mounted rotation sensor",
                    ));
                }
            }
        }
        Ok(effective)
    }
}

/// Choose mounted observations independently of the motor output groups.
fn resolve_sensors(
    hardware: &CadHardware,
    cad: &Bounds,
    transmission: &Transmission<'_>,
    tracking: &[String],
    wheels: &Wheels,
) -> Result<Vec<TrackingSensor>, DescriptionError> {
    let mut sensors = Vec::new();
    for id in tracking {
        let part = &hardware.components[id];
        let port = part
            .smart_port
            .ok_or_else(|| invalid(format!("unwired tracking source '{id}'")))?;
        if part.mount.is_none() {
            return Err(invalid(format!("tracking source '{id}' needs a mount")));
        }
        match part.kind {
            DeviceKind::Inertial => {
                sensors.push(TrackingSensor::Imu(port));
            }
            DeviceKind::Distance => {
                sensors.push(TrackingSensor::Range(port));
            }
            DeviceKind::Rotation => {
                let shaft = transmission
                    .part(id, false, &part.attachment)?
                    .ok_or_else(|| invalid(format!("tracking source '{id}' needs a shaft")))?;
                for (motor_id, motor) in &hardware.components {
                    if motor.kind == DeviceKind::Motor
                        && motor.smart_port.is_some()
                        && transmission
                            .part(motor_id, true, &motor.attachment)?
                            .is_some_and(|motor_shaft| motor_shaft.group == shaft.group)
                    {
                        return Err(invalid(format!(
                            "tracking wheel '{id}' is powered by '{motor_id}'"
                        )));
                    }
                }
                let diameter_m = wheels
                    .tracking_diameter(cad, transmission, shaft)?
                    .ok_or_else(|| invalid(format!("'{id}' needs a passive tracking wheel")))?;
                sensors.push(TrackingSensor::Wheel { port, diameter_m });
            }
            _ => return Err(invalid(format!("invalid tracking source '{id}'"))),
        }
    }
    sensors.sort_by_key(|s| match s {
        TrackingSensor::Imu(_) => 0,
        TrackingSensor::Wheel { .. } => 1,
        TrackingSensor::Range(_) => 2,
    });
    if sensors
        .iter()
        .filter(|s| matches!(s, TrackingSensor::Imu(_)))
        .count()
        > 1
    {
        return Err(invalid("select at most one tracking IMU"));
    }
    // TrackingSources implements tuples up to 12 entries, including drive encoders.
    if sensors.len() >= 12 {
        return Err(invalid("select at most 11 sensors in Tracking sources"));
    }
    Ok(sensors)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn example() -> FirmwareModel {
        FirmwareModel::read(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/robot.ozton"),
        )
        .unwrap()
    }

    #[test]
    fn resolves_wheel_trains_and_mounts_from_the_example() {
        let drive = DifferentialHardware::resolve(&example(), Calibration::default()).unwrap();
        assert!((drive.track_width_m - 0.328012).abs() < 1e-6);
        assert!((drive.wheel_diameter_m - 0.06985).abs() < 1e-9);
        for (side, ports) in [(&drive.left, [1, 2, 3]), (&drive.right, [4, 5, 6])] {
            assert_eq!(side.iter().map(|m| m.port).collect::<Vec<_>>(), ports);
            for (m, expected) in side.iter().zip([4. / 3., 4. / 3., 4.]) {
                assert!((m.wheel_turns_per_motor_turn - expected).abs() < 1e-9);
            }
        }
        assert!(matches!(&drive.sensors[..], [TrackingSensor::Imu(10)]));
    }

    #[test]
    fn incomplete_or_inconsistent_drives_fail_at_build_time() {
        let mut doc = example();
        doc.hardware
            .components
            .retain(|_, p| !matches!(p.smart_port, Some(1..=3)));
        assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

        let mut doc = example();
        doc.configuration.drive_wheels = Some([vec!["stale".into()]].into());
        assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

        let mut doc = example();
        let wheels = &mut doc.constraints.as_mut().unwrap().wheels;
        doc.configuration.drive_wheels =
            Some(wheels.iter().map(|w| w.occurrence.clone()).collect());
        wheels[0].radius_m *= 1.5;
        assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

        let mut doc = example();
        doc.constraints.as_mut().unwrap().wheels[0].spin_axis_onshape = [0., 1., 0.];
        assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());
    }

    #[test]
    fn detached_motor_must_be_released_explicitly() {
        let mut doc = example();
        let (id, _) = doc
            .hardware
            .components
            .iter()
            .find(|(_, p)| p.smart_port == Some(2))
            .unwrap();
        doc.configuration.assignments = serde_json::from_value(serde_json::json!({
            "motor_assignments":{(id):{"joint_id": null}}
        }))
        .unwrap();
        assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());
        doc.hardware
            .drivetrain
            .as_mut()
            .unwrap()
            .left
            .retain(|key| key != id);
        let drive = DifferentialHardware::resolve(&doc, Calibration::default()).unwrap();
        assert_eq!(
            drive.left.iter().map(|m| m.port).collect::<Vec<_>>(),
            [1, 3]
        );
        assert!(drive.robot.devices.contains_key(id));
    }

    #[test]
    fn a_mounted_pod_uses_its_own_wheel_and_skips_mechanism_encoders() {
        let mut data: serde_json::Value = crate::document::read(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/robot.ozton"),
        )
        .unwrap();
        data["constraints"]["joints"]
            .as_array_mut()
            .unwrap()
            .push(serde_json::json!({"id":"pod","child_body":"pod_wheel"}));
        data["constraints"]["wheels"].as_array_mut().unwrap().push(serde_json::json!({
            "body_id":"pod_wheel","occurrence":["pod"],"center_onshape_m":[0.,0.,0.0254],"radius_m":0.0254
        }));
        let mut doc: FirmwareModel = serde_json::from_value(data).unwrap();
        doc.hardware
            .drivetrain
            .as_mut()
            .unwrap()
            .tracking
            .push("pod-7".into());
        let mount = doc
            .hardware
            .components
            .values()
            .find_map(|p| p.mount)
            .unwrap();
        for (port, joint) in [(7, Some("pod")), (8, None)] {
            doc.hardware.components.insert(
                format!("pod-{port}"),
                crate::assembly::HardwareComponent {
                    attachment: Attachment::Surveyed {
                        body: "chassis".into(),
                        joint: joint.map(str::to_string),
                    },
                    smart_port: Some(port),
                    kind: DeviceKind::Rotation,
                    gearset: None,
                    reversed: false,
                    label: None,
                    mount: Some(mount),
                },
            );
        }
        let drive = DifferentialHardware::resolve(&doc, Calibration::default()).unwrap();
        assert!(
            matches!(&drive.sensors[..],[TrackingSensor::Imu(10),TrackingSensor::Wheel{port:7,diameter_m}] if (*diameter_m-0.0508).abs()<1e-10)
        );
    }

    #[test]
    fn only_explicit_assignments_create_a_drive() {
        use crate::assembly::FirmwareHardware;
        let resolve = |doc| FirmwareHardware::resolve(doc, Calibration::default());
        let mut doc = example();
        doc.hardware.drivetrain = None;
        assert!(matches!(resolve(doc), Ok(FirmwareHardware::Devices(..))));
        let mut doc = example();
        doc.configuration.drive_wheels = None;
        assert!(resolve(doc).is_err());
        let mut doc = example();
        let setup = doc.hardware.drivetrain.as_mut().unwrap();
        std::mem::swap(&mut setup.left, &mut setup.right);
        assert!(resolve(doc).is_err());
        let mut doc = example();
        let setup = doc.hardware.drivetrain.as_mut().unwrap();
        setup.left.push(setup.left[0].clone());
        assert!(resolve(doc).is_err());
    }
}
