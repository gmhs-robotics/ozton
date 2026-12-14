//! Synthetic Onshape assembly fixture for deterministic importer unit tests.

use crate::{
    assembly::{
        AssemblyFeature, AssemblyInstance, MateConnector, MateEntity, MateFeatureData, Occurrence,
        OnshapeAssembly, RootAssembly,
    },
    math::translate,
};

/// Build a synthetic Onshape assembly JSON fixture featuring:
/// - C-channel frame (`FASTENED`)
/// - Left & right 600 RPM Blue motors driving 36T->48T spur gear meshes -> 2.75" Omni wheels
/// - Sliding carriage (`SLIDER` mate) + revolute arm (`REVOLUTE` mate)
/// - V5 IMU, Distance sensor, and 50mm Pneumatic cylinder + Air Reservoir
pub fn synthetic_onshape_fixture() -> OnshapeAssembly {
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
                MateEntity {
                    mated_occurrence: vec![a.into()],
                    mated_cs: None,
                },
                MateEntity {
                    mated_occurrence: vec![b.into()],
                    mated_cs: None,
                },
            ],
            ..Default::default()
        },
        ..Default::default()
    };

    OnshapeAssembly {
        name: "Synthetic V5 CAD Robot".into(),
        up_axis: "z".into(),
        root_assembly: RootAssembly {
            name: "Synthetic V5 CAD Robot".into(),
            instances: vec![
                inst("ch_l", "Left 2x1x25 C-Channel", None, true),
                inst("ch_r", "Right 2x1x25 C-Channel", None, false),
                inst("m_left", "Left V5 Smart Motor Blue 600RPM", Some("276-4840"), false),
                inst("g_l36", "36T High Strength Gear", None, false),
                inst("g_l48", "48T High Strength Gear", None, false),
                inst("w_l", "2.75 in Omni Wheel Left", Some("276-2185"), false),
                inst("m_right", "Right V5 Smart Motor Blue 600RPM", Some("276-4840"), false),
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
