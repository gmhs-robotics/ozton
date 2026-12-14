//! Placeholder VEX V5 robot assemblies and synthetic Onshape assembly fixture
//! for development and testing when robot CAD is incomplete.

use ozton_sim_core::{
    MotorGearset, MotorInputSpec, SimRobotSpec, SpecSource, TransmissionKind, TransmissionSpec,
    TransmissionTarget, WheelKind, WheelSpec,
};

use crate::{
    assembly::{
        AssemblyFeature, AssemblyInstance, MateConnector, MateEntity, MateFeatureData,
        Occurrence, OnshapeAssembly, RootAssembly,
    },
    math::translate,
    ImportReport, ImportResult,
};

/// Generate a built-in placeholder VEX V5 robot assembly:
/// `"tank"` (6-motor + lift + pneumatic clamp), `"mecanum"` (4-motor mecanum),
/// `"xdrive"` (4-motor 45° omni X-drive), or `"lift_pneumatic"`.
pub fn placeholder_assembly(template: &str) -> ImportResult {
    let key = template.trim().to_ascii_lowercase();
    let spec = match key.as_str() {
        "mecanum" | "holonomic" | "mecanum_4m" => SimRobotSpec::placeholder_mecanum(),
        "xdrive" | "x_drive" | "x-drive" => placeholder_xdrive(),
        _ => SimRobotSpec::placeholder_tank(),
    };
    let report = ImportReport {
        robot_name: spec.name.clone(),
        total_occurrences: spec.bodies.len() + spec.wheels.len() + spec.sensors.len(),
        rigid_bodies: spec.bodies.len(),
        joints: spec.joints.len(),
        recognized_motors: spec.transmissions.iter().map(|t| t.motors.len()).sum(),
        recognized_wheels: spec.wheels.len(),
        recognized_sensors: spec.sensors.len(),
        recognized_pneumatics: spec.pneumatics.cylinders.len(),
        inferred_transmissions: spec.transmissions.len(),
        warnings: vec![format!("Placeholder assembly '{}' generated.", key)],
    };
    ImportResult { spec, report }
}

fn placeholder_xdrive() -> SimRobotSpec {
    let mut spec = SimRobotSpec::placeholder_mecanum();
    spec.name = "Placeholder X-Drive V5".into();
    spec.source = SpecSource::Placeholder {
        template: "xdrive_4m".into(),
    };
    let s = core::f64::consts::FRAC_1_SQRT_2;
    let r = 3.25 * 0.5 * ozton_sim_core::spec::INCH_M;
    spec.wheels = vec![
        WheelSpec { id: "fl".into(), group: "fl".into(), kind: WheelKind::Omni, position_m: [-0.15, 0.15, r], drive_axis_xy: [s, s], radius_m: r, width_m: 0.025, mu_long: None, mu_lat: None, load_share: 0.25 },
        WheelSpec { id: "fr".into(), group: "fr".into(), kind: WheelKind::Omni, position_m: [0.15, 0.15, r], drive_axis_xy: [-s, s], radius_m: r, width_m: 0.025, mu_long: None, mu_lat: None, load_share: 0.25 },
        WheelSpec { id: "rl".into(), group: "rl".into(), kind: WheelKind::Omni, position_m: [-0.15, -0.15, r], drive_axis_xy: [-s, s], radius_m: r, width_m: 0.025, mu_long: None, mu_lat: None, load_share: 0.25 },
        WheelSpec { id: "rr".into(), group: "rr".into(), kind: WheelKind::Omni, position_m: [0.15, -0.15, r], drive_axis_xy: [s, s], radius_m: r, width_m: 0.025, mu_long: None, mu_lat: None, load_share: 0.25 },
    ];
    spec.transmissions = vec![
        TransmissionSpec { id: "fl_tx".into(), name: "FL".into(), kind: TransmissionKind::Direct, motors: vec![MotorInputSpec { port: 11, gearset: MotorGearset::Green, ratio_out_per_motor: 1.0, reversed: false }], target: TransmissionTarget::WheelGroup { group: "fl".into() }, efficiency: 0.88, stiction_nm: 0.015, reflected_inertia: 0.0012 },
        TransmissionSpec { id: "fr_tx".into(), name: "FR".into(), kind: TransmissionKind::Direct, motors: vec![MotorInputSpec { port: 12, gearset: MotorGearset::Green, ratio_out_per_motor: 1.0, reversed: false }], target: TransmissionTarget::WheelGroup { group: "fr".into() }, efficiency: 0.88, stiction_nm: 0.015, reflected_inertia: 0.0012 },
        TransmissionSpec { id: "rl_tx".into(), name: "RL".into(), kind: TransmissionKind::Direct, motors: vec![MotorInputSpec { port: 19, gearset: MotorGearset::Green, ratio_out_per_motor: 1.0, reversed: false }], target: TransmissionTarget::WheelGroup { group: "rl".into() }, efficiency: 0.88, stiction_nm: 0.015, reflected_inertia: 0.0012 },
        TransmissionSpec { id: "rr_tx".into(), name: "RR".into(), kind: TransmissionKind::Direct, motors: vec![MotorInputSpec { port: 20, gearset: MotorGearset::Green, ratio_out_per_motor: 1.0, reversed: false }], target: TransmissionTarget::WheelGroup { group: "rr".into() }, efficiency: 0.88, stiction_nm: 0.015, reflected_inertia: 0.0012 },
    ];
    spec
}

/// Build a realistic synthetic Onshape assembly JSON structure featuring:
/// - C-channel chassis frame (FASTENED)
/// - Left & right 600 RPM Blue motors driving 36T->48T spur gear meshes (exact 0.75 ratio!) -> 2.75" Omni wheels
/// - Sliding lift carriage (SLIDER mate) + revolute pivot arm (REVOLUTE mate)
/// - V5 IMU, Distance sensor, Rotation sensor, and 50mm Pneumatic cylinder + Air Reservoir
pub fn synthetic_onshape_fixture() -> OnshapeAssembly {
    // 36T + 48T center distance = 84 * 0.000529 = 0.044436 m
    let gear_dy = (36.0 + 48.0) * crate::vex_catalog::PITCH_RADIUS_PER_TOOTH;
    let inst = |id: &str, name: &str, sku: Option<&str>, fixed: bool| AssemblyInstance {
        id: id.into(),
        name: name.into(),
        instance_type: "Part".into(),
        part_id: id.into(),
        part_number: sku.map(str::to_owned),
        fixed,
        ..Default::default()
    };
    let occ = |id: &str, pos: [f64; 3], fixed: bool| Occurrence {
        path: vec![id.into()],
        transform: translate(pos),
        fixed,
        ..Default::default()
    };
    let fastened = |id: &str, a: &str, b: &str| AssemblyFeature {
        id: id.into(),
        name: format!("Fastened {a}-{b}"),
        feature_type: "mate".into(),
        feature_data: MateFeatureData {
            mate_type: "FASTENED".into(),
            mated_entities: vec![
                MateEntity { mated_occurrence: vec![a.into()], mated_cs: None },
                MateEntity { mated_occurrence: vec![b.into()], mated_cs: None },
            ],
            ..Default::default()
        },
        ..Default::default()
    };

    OnshapeAssembly {
        name: "Synthetic V5 Tank".into(),
        up_axis: "z".into(),
        root_assembly: RootAssembly {
            name: "Synthetic V5 Tank".into(),
            instances: vec![
                inst("ch_l", "Left 2x1x25 C-Channel", None, true),
                inst("ch_r", "Right 2x1x25 C-Channel", None, false),
                inst("m_left", "Left Drive V5 Smart Motor Blue 600RPM", Some("276-4840"), false),
                inst("g_l36", "36T High Strength Gear", None, false),
                inst("g_l48", "48T High Strength Gear", None, false),
                inst("w_l", "2.75 in Omni Wheel Left", Some("276-2185"), false),
                inst("m_right", "Right Drive V5 Smart Motor Blue 600RPM", Some("276-4840"), false),
                inst("g_r36", "36T High Strength Gear", None, false),
                inst("g_r48", "48T High Strength Gear", None, false),
                inst("w_r", "2.75 in Omni Wheel Right", Some("276-2185"), false),
                inst("lift_rail", "Lift Carriage Aluminum", None, false),
                inst("pivot_arm", "Pivot Arm", None, false),
                inst("imu", "V5 Inertial Sensor", Some("276-4855"), false),
                inst("front_range", "Front V5 Distance Sensor", Some("276-4852"), false),
                inst("cyl", "50mm Pneumatic Cylinder", None, false),
                inst("tank", "V5 Air Reservoir Tank", None, false),
            ],
            occurrences: vec![
                occ("ch_l", [-0.15, 0.0, 0.05], true),
                occ("ch_r", [0.15, 0.0, 0.05], false),
                occ("m_left", [-0.13, 0.0, 0.04], false),
                occ("g_l36", [-0.15, 0.0, 0.04], false),
                occ("g_l48", [-0.15, gear_dy, 0.04], false),
                occ("w_l", [-0.17, gear_dy, 0.04], false),
                occ("m_right", [0.13, 0.0, 0.04], false),
                occ("g_r36", [0.15, 0.0, 0.04], false),
                occ("g_r48", [0.15, gear_dy, 0.04], false),
                occ("w_r", [0.17, gear_dy, 0.04], false),
                occ("lift_rail", [0.0, 0.08, 0.16], false),
                occ("pivot_arm", [0.0, 0.14, 0.20], false),
                occ("imu", [0.0, 0.01, 0.08], false),
                occ("front_range", [0.0, 0.18, 0.10], false),
                occ("cyl", [0.0, -0.15, 0.10], false),
                occ("tank", [0.0, -0.10, 0.08], false),
            ],
            features: vec![
                fastened("f1", "ch_l", "ch_r"),
                fastened("f2", "ch_l", "m_left"),
                fastened("f3", "ch_l", "g_l36"),
                fastened("f4", "ch_l", "g_l48"),
                fastened("f5", "ch_l", "w_l"),
                fastened("f6", "ch_r", "m_right"),
                fastened("f7", "ch_r", "g_r36"),
                fastened("f8", "ch_r", "g_r48"),
                fastened("f9", "ch_r", "w_r"),
                fastened("f10", "ch_l", "imu"),
                fastened("f11", "ch_l", "front_range"),
                fastened("f12", "ch_l", "cyl"),
                fastened("f13", "ch_l", "tank"),
                AssemblyFeature {
                    id: "mate_lift".into(),
                    name: "Lift Slider".into(),
                    feature_type: "mate".into(),
                    feature_data: MateFeatureData {
                        mate_type: "SLIDER".into(),
                        linear_limits: Some([0.0, 0.42]),
                        mated_entities: vec![
                            MateEntity {
                                mated_occurrence: vec!["ch_l".into()],
                                mated_cs: Some(MateConnector {
                                    origin: [0.15, 0.08, 0.11],
                                    x_axis: [1.0, 0.0, 0.0],
                                    y_axis: [0.0, 1.0, 0.0],
                                    z_axis: [0.0, 0.0, 1.0],
                                }),
                            },
                            MateEntity {
                                mated_occurrence: vec!["lift_rail".into()],
                                mated_cs: Some(MateConnector {
                                    origin: [0.0, 0.0, 0.0],
                                    x_axis: [1.0, 0.0, 0.0],
                                    y_axis: [0.0, 1.0, 0.0],
                                    z_axis: [0.0, 0.0, 1.0],
                                }),
                            },
                        ],
                        ..Default::default()
                    },
                    ..Default::default()
                },
                AssemblyFeature {
                    id: "mate_pivot".into(),
                    name: "Pivot Revolute".into(),
                    feature_type: "mate".into(),
                    feature_data: MateFeatureData {
                        mate_type: "REVOLUTE".into(),
                        angular_limits: Some([0.0, core::f64::consts::PI]),
                        mated_entities: vec![
                            MateEntity {
                                mated_occurrence: vec!["lift_rail".into()],
                                mated_cs: Some(MateConnector {
                                    origin: [0.0, 0.06, 0.04],
                                    x_axis: [0.0, 1.0, 0.0],
                                    y_axis: [0.0, 0.0, 1.0],
                                    z_axis: [1.0, 0.0, 0.0],
                                }),
                            },
                            MateEntity {
                                mated_occurrence: vec!["pivot_arm".into()],
                                mated_cs: Some(MateConnector {
                                    origin: [0.0, 0.0, 0.0],
                                    x_axis: [0.0, 1.0, 0.0],
                                    y_axis: [0.0, 0.0, 1.0],
                                    z_axis: [1.0, 0.0, 0.0],
                                }),
                            },
                        ],
                        ..Default::default()
                    },
                    ..Default::default()
                },
            ],
            ..Default::default()
        },
        ..Default::default()
    }
}
