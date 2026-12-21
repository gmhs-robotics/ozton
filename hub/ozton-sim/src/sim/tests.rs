//! Unit tests for general-purpose `SimWorld`, dynamic `SimRobotSpec` port discovery,
//! virtual controller/ADI/pneumatic/motor/sensor FFI bindings, and IPC command decoding.

use std::{ffi::CString, sync::Mutex};

use ozton_sim_core::{
    motor::{MotorControlMode, MotorGearset},
    protocol::{
        CMD_CONTROLLER, CMD_LOAD_PARAMS, CMD_QUIT, CMD_RESET_POSE, CMD_RESET_WORLD, CMD_SET_COMP,
        CMD_SET_SPEED, CMD_TOUCH, ControllerInput, HubCommand, SimSpeed, btn, decode_command,
    },
    spec::{
        PhysicsParams, RotationTarget, SensorKind, SensorSpec, SimRobotSpec,
    },
};
use vex_sdk::{
    V5_AdiPortConfiguration, V5_ControllerId, V5_ControllerIndex, V5_ControllerStatus,
    V5_DeviceBumperState, V5_DeviceGpsAttitude, V5_DeviceGpsQuaternion, V5_DeviceGpsRaw,
    V5_DeviceImuAttitude, V5_DeviceImuQuaternion, V5_DeviceImuRaw, V5_DeviceOpticalRgb,
    V5_DeviceType, V5_MAX_DEVICE_PORTS, V5MotorBrakeMode, V5MotorControlMode, V5MotorEncoderUnits,
    V5MotorGearset,
};

use super::{INTERNAL_ADI_PORT, handle_from_index, parse_pose_jitter, port_device_type_for_spec, world};
use crate::{
    abs_enc::{
        vexDeviceAbsEncAngleGet, vexDeviceAbsEncPositionGet, vexDeviceAbsEncPositionSet,
        vexDeviceAbsEncReset, vexDeviceAbsEncReverseFlagGet, vexDeviceAbsEncReverseFlagSet,
    },
    adi::{
        vexDeviceAdiPortConfigGet, vexDeviceAdiPortConfigSet, vexDeviceAdiValueGet,
        vexDeviceAdiValueSet, vexDeviceBumperGet,
    },
    controller::{vexControllerConnectionStatusGet, vexControllerGet, vexControllerTextSet},
    device::{
        vexDeviceGetByIndex, vexDeviceGetStatus, vexDeviceGetTimestamp, vexDevicesGetNumberByType,
    },
    gps::{
        vexDeviceGpsAttitudeGet, vexDeviceGpsDegreesGet, vexDeviceGpsHeadingGet,
        vexDeviceGpsQuaternionGet, vexDeviceGpsRawAccelGet, vexDeviceGpsRawGyroGet,
        vexDeviceGpsStatusGet,
    },
    imu::{
        vexDeviceImuAttitudeGet, vexDeviceImuDegreesGet, vexDeviceImuHeadingGet,
        vexDeviceImuQuaternionGet, vexDeviceImuRawAccelGet, vexDeviceImuRawGyroGet,
    },
    motor::{
        vexDeviceMotorAbsoluteTargetSet, vexDeviceMotorBrakeModeGet, vexDeviceMotorBrakeModeSet,
        vexDeviceMotorCurrentLimitFlagGet, vexDeviceMotorEncoderUnitsGet,
        vexDeviceMotorEncoderUnitsSet, vexDeviceMotorFaultsGet, vexDeviceMotorGearingGet,
        vexDeviceMotorGearingSet, vexDeviceMotorModeGet, vexDeviceMotorOverTempFlagGet,
        vexDeviceMotorPositionGet, vexDeviceMotorPositionRawGet, vexDeviceMotorPositionReset,
        vexDeviceMotorPositionSet, vexDeviceMotorRelativeTargetSet, vexDeviceMotorServoTargetSet,
        vexDeviceMotorTargetGet, vexDeviceMotorVelocityGet, vexDeviceMotorVelocitySet,
        vexDeviceMotorVelocityUpdate, vexDeviceMotorVoltageSet,
    },
    optical::{
        vexDeviceOpticalBrightnessGet, vexDeviceOpticalHueGet, vexDeviceOpticalLedPwmGet,
        vexDeviceOpticalLedPwmSet, vexDeviceOpticalProximityGet, vexDeviceOpticalRgbGet,
        vexDeviceOpticalSatGet,
    },
    pneumatic::{
        vexDevicePneumaticActuationStatusGet, vexDevicePneumaticCylinderPwmSet,
        vexDevicePneumaticCylinderSet, vexDevicePneumaticStatusGet,
    },
};

/// Serialize tests that mutate the global `SimWorld` singleton via FFI calls.
static FFI_TEST_LOCK: Mutex<()> = Mutex::new(());
static TEST_SPEC_INIT: std::sync::Once = std::sync::Once::new();

fn test_cad_robot_spec() -> SimRobotSpec {
    use ozton_sim_core::{
        add_wheel_assembly, BodySpec, ColliderShape, ColliderSpec, ColliderSurface, FootprintSpec,
        JointKind, JointSpec, MechanicalNode, MotorSpec, PhysicsParams, PneumaticCylinderSpec,
        PneumaticSystemSpec, RotationTarget, ShaftSpec, SpecSource, WheelSurfaceKind,
        SIM_SPEC_SCHEMA_VERSION,
    };
    let mut bodies = vec![
        BodySpec {
            id: "chassis".into(),
            name: "Chassis".into(),
            is_chassis: true,
            mass_kg: 5.5,
            com_local_m: [0.0, 0.0, 0.12],
            inertia_diag_kg_m2: [0.20, 0.22, 0.32],
            initial_pos_local_m: [0.0; 3],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0, 0.0, 0.16],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box { half_extents_m: [0.19, 0.19, 0.13] },
                friction: 0.25,
                restitution: 0.12,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        },
        BodySpec {
            id: "clamp_jaw".into(),
            name: "Clamp".into(),
            is_chassis: false,
            mass_kg: 0.2,
            com_local_m: [0.0; 3],
            inertia_diag_kg_m2: [0.002; 3],
            initial_pos_local_m: [0.0, -0.17, 0.10],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0; 3],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box { half_extents_m: [0.04, 0.03, 0.03] },
                friction: 0.5,
                restitution: 0.05,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        },
    ];
    let mut joints = vec![JointSpec {
        id: "clamp_joint".into(),
        name: "Clamp Slide".into(),
        parent_body: "chassis".into(),
        child_body: "clamp_jaw".into(),
        kind: JointKind::Prismatic { axis: [0.0, 0.0, -1.0], limits_m: Some([0.0, 0.05]) },
        parent_anchor_m: [0.0, -0.17, 0.10],
        child_anchor_m: [0.0; 3],
        damping: 4.0,
        stiffness: 0.0,
        home_position: 0.0,
    }];
    let w_jid = add_wheel_assembly(
        &mut bodies,
        &mut joints,
        "w_l",
        "Left Wheel",
        "chassis",
        [-0.16, 0.0, 0.05],
        [-1.0, 0.0, 0.0],
        0.05,
        0.025,
        0.1,
        ColliderSurface::AnisotropicWheel {
            kind: WheelSurfaceKind::Omni,
            spin_axis_local: [-1.0, 0.0, 0.0],
            radius_m: 0.05,
            mu_long: None,
            mu_lat: None,
        },
    );
    let r_jid = add_wheel_assembly(
        &mut bodies,
        &mut joints,
        "w_r",
        "Right Wheel",
        "chassis",
        [0.16, 0.0, 0.05],
        [-1.0, 0.0, 0.0],
        0.05,
        0.025,
        0.1,
        ColliderSurface::AnisotropicWheel {
            kind: WheelSurfaceKind::Omni,
            spin_axis_local: [-1.0, 0.0, 0.0],
            radius_m: 0.05,
            mu_long: None,
            mu_lat: None,
        },
    );
    SimRobotSpec {
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: "Test CAD Robot".into(),
        source: SpecSource::Custom,
        footprint: FootprintSpec::default(),
        physics: PhysicsParams::default(),
        bodies,
        joints,
        shafts: vec![ShaftSpec {
            id: "aux_shaft".into(),
            name: "Aux Shaft".into(),
            inertia_kg_m2: 0.0005,
            damping_nm_s_per_rad: 0.001,
            stiction_nm: 0.005,
        }],
        motors: vec![
            MotorSpec { id: "m11".into(), name: "M11".into(), port: 11, gearset: MotorGearset::Blue, reversed: false, node: MechanicalNode::Joint { id: w_jid.clone() } },
            MotorSpec { id: "m19".into(), name: "M19".into(), port: 19, gearset: MotorGearset::Blue, reversed: false, node: MechanicalNode::Joint { id: r_jid } },
            MotorSpec { id: "m12".into(), name: "M12".into(), port: 12, gearset: MotorGearset::Green, reversed: false, node: MechanicalNode::Shaft { id: "aux_shaft".into() } },
        ],
        connections: Vec::new(),
        pneumatics: PneumaticSystemSpec {
            tank_volume_l: 0.33,
            initial_pressure_psi: 100.0,
            regulated_pressure_psi: 60.0,
            cylinders: vec![PneumaticCylinderSpec {
                id: "cyl_a".into(),
                name: "Clamp Cylinder".into(),
                adi_port: 1,
                double_acting: true,
                bore_m: 0.010,
                stroke_m: 0.050,
                joint_id: Some("clamp_joint".into()),
                actuation_delay_s: 0.030,
                air_per_stroke_l: 0.018,
            }],
        },
        sensors: vec![
            SensorSpec { id: "radio".into(), name: "Radio".into(), port: 1, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.0, 0.2], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Radio },
            SensorSpec { id: "imu".into(), name: "IMU".into(), port: 15, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.0, 0.08], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Imu },
            SensorSpec { id: "rot".into(), name: "Wheel Rot".into(), port: 17, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.0, 0.05], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Rotation { target: RotationTarget::Node { node: MechanicalNode::Joint { id: w_jid }, revs_per_unit: 1.0 / core::f64::consts::TAU } } },
            SensorSpec { id: "front".into(), name: "Front".into(), port: 10, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.19, 0.10], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Distance },
        ],
        device_bindings: Default::default(),
        cad: None,
        brain_screen: None,
        start_poses: Default::default(),
    }
}

fn ensure_test_spec_env() {
    TEST_SPEC_INIT.call_once(|| {
        let path = std::env::temp_dir().join(format!("ozton-sim-test-spec-{}.json", std::process::id()));
        test_cad_robot_spec().write_json(&path).unwrap();
        // Safety: initialized once under FFI_TEST_LOCK before SimWorld::new() reads env.
        unsafe {
            std::env::set_var("OZTON_SIM_ROBOT_SPEC", &path);
        }
    });
}

#[test]
fn dynamic_port_discovery_from_sim_robot_spec() {
    let mut spec = test_cad_robot_spec();
    assert_eq!(
        port_device_type_for_spec(&spec, 1),
        V5_DeviceType::kDeviceTypeRadioSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 11),
        V5_DeviceType::kDeviceTypeMotorSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 15),
        V5_DeviceType::kDeviceTypeImuSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 17),
        V5_DeviceType::kDeviceTypeAbsEncSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 10),
        V5_DeviceType::kDeviceTypeDistanceSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 7),
        V5_DeviceType::kDeviceTypeNoSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, INTERNAL_ADI_PORT),
        V5_DeviceType::kDeviceTypeAdiSensor
    );

    // Add Optical, GPS, Vision, and an ADI expander on unused ports
    spec.sensors.push(SensorSpec {
        id: "opt".into(),
        name: "Optical".into(),
        port: 6,
        adi_port: None,
        body_id: "chassis".into(),
        mount_m: [0.0; 3],
        mount_rpy_rad: [0.0; 3],
        reversed: false,
        kind: SensorKind::Optical,
    });
    spec.sensors.push(SensorSpec {
        id: "gps".into(),
        name: "GPS".into(),
        port: 7,
        adi_port: None,
        body_id: "chassis".into(),
        mount_m: [0.0; 3],
        mount_rpy_rad: [0.0; 3],
        reversed: false,
        kind: SensorKind::Gps,
    });
    spec.sensors.push(SensorSpec {
        id: "vis".into(),
        name: "Vision".into(),
        port: 8,
        adi_port: None,
        body_id: "chassis".into(),
        mount_m: [0.0; 3],
        mount_rpy_rad: [0.0; 3],
        reversed: false,
        kind: SensorKind::Vision,
    });
    spec.sensors.push(SensorSpec {
        id: "expander".into(),
        name: "ADI Expander".into(),
        port: 9,
        adi_port: Some(1),
        body_id: "chassis".into(),
        mount_m: [0.0; 3],
        mount_rpy_rad: [0.0; 3],
        reversed: false,
        kind: SensorKind::AdiDigitalOut,
    });

    assert_eq!(
        port_device_type_for_spec(&spec, 6),
        V5_DeviceType::kDeviceTypeOpticalSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 7),
        V5_DeviceType::kDeviceTypeGpsSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 8),
        V5_DeviceType::kDeviceTypeVisionSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 9),
        V5_DeviceType::kDeviceTypeAdiSensor
    );

    // Verify FFI vexDeviceGetStatus matches world's spec + internal ADI port
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    ensure_test_spec_env();
    let mut statuses = [V5_DeviceType::kDeviceTypeNoSensor; V5_MAX_DEVICE_PORTS];
    let n = unsafe { vexDeviceGetStatus(statuses.as_mut_ptr()) };
    assert!(n >= 21);
    assert_eq!(
        statuses[INTERNAL_ADI_PORT - 1],
        V5_DeviceType::kDeviceTypeAdiSensor
    );
    assert_eq!(
        vexDevicesGetNumberByType(V5_DeviceType::kDeviceTypeImuSensor),
        1
    );
}

#[test]
fn virtual_controller_axes_buttons_and_display_lines() {
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    ensure_test_spec_env();
    {
        let mut w = world().lock().unwrap();
        w.controllers[0] = ControllerInput {
            id: 0,
            connected: true,
            left_x: -42,
            left_y: 127,
            right_x: 64,
            right_y: -100,
            buttons: btn::L1 | btn::R2 | btn::UP | btn::A | btn::X,
        };
        w.controllers[1] = ControllerInput {
            id: 1,
            connected: false,
            left_x: 50,
            ..ControllerInput::default()
        };
    }

    assert_eq!(
        vexControllerConnectionStatusGet(V5_ControllerId::kControllerMaster),
        V5_ControllerStatus::kV5ControllerVexnet
    );
    assert_eq!(
        vexControllerConnectionStatusGet(V5_ControllerId::kControllerPartner),
        V5_ControllerStatus::kV5ControllerOffline
    );

    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::Axis1
        ),
        64
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::Axis2
        ),
        -100
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::Axis3
        ),
        127
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::Axis4
        ),
        -42
    );

    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonL1
        ),
        1
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonL2
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonR1
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonR2
        ),
        1
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonUp
        ),
        1
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonDown
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonLeft
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonRight
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonX
        ),
        1
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonB
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonY
        ),
        0
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::ButtonA
        ),
        1
    );
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerMaster,
            V5_ControllerIndex::BatteryCapacity
        ),
        100
    );
    // Offline partner controller reads 0
    assert_eq!(
        vexControllerGet(
            V5_ControllerId::kControllerPartner,
            V5_ControllerIndex::Axis4
        ),
        0
    );

    let msg = CString::new("READY").unwrap();
    assert_eq!(vexControllerTextSet(0, 1, 0, msg.as_ptr().cast()), 1);
    let w = world().lock().unwrap();
    assert_eq!(w.controller_lines[0][0], "READY");
}

#[test]
fn adi_and_pneumatic_actuation_and_pressure_drop() {
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    ensure_test_spec_env();
    let adi_dev = vexDeviceGetByIndex((INTERNAL_ADI_PORT - 1) as u32);
    {
        let mut w = world().lock().unwrap();
        let start_pose = w.start_pose;
        w.physics.reset_world(start_pose);
    }

    // Configure ADI port 0 (A) as DigitalOut and port 1 (B) as LegacyButton
    vexDeviceAdiPortConfigSet(
        adi_dev,
        0,
        V5_AdiPortConfiguration::kAdiPortTypeDigitalOut,
    );
    vexDeviceAdiPortConfigSet(
        adi_dev,
        1,
        V5_AdiPortConfiguration::kAdiPortTypeLegacyButton,
    );
    assert_eq!(
        vexDeviceAdiPortConfigGet(adi_dev, 0),
        V5_AdiPortConfiguration::kAdiPortTypeDigitalOut
    );
    assert_eq!(vexDeviceBumperGet(adi_dev), V5_DeviceBumperState::kBumperReleased);

    vexDeviceAdiValueSet(adi_dev, 1, 1);
    assert_eq!(vexDeviceBumperGet(adi_dev), V5_DeviceBumperState::kBumperPressed);

    // Port 0 (1-based ADI A) drives cylinder 0 in placeholder_tank
    let initial_psi = {
        let w = world().lock().unwrap();
        w.physics.pneumatics.reservoir_pressure_psi
    };
    vexDeviceAdiValueSet(adi_dev, 0, 1);
    assert_eq!(vexDeviceAdiValueGet(adi_dev, 0), 1);

    // Step 50 ms so the 30 ms solenoid delay completes
    {
        let mut w = world().lock().unwrap();
        for _ in 0..50 {
            w.physics.step(0.001, false);
        }
        assert!(w.physics.pneumatics.cylinders[0].valve_extended);
        assert_eq!(w.physics.pneumatics.cylinders[0].actuation_count, 1);
        assert!(w.physics.pneumatics.reservoir_pressure_psi < initial_psi);
    }

    // Verify pneumatic FFI reads status & actuation counts
    let status = vexDevicePneumaticStatusGet(adi_dev);
    assert_eq!(status & 0x01, 0x01);
    let mut ac1 = 0u16;
    let mut ac2 = 0u16;
    let mut ac3 = 0u16;
    let mut ac4 = 0u16;
    let count = vexDevicePneumaticActuationStatusGet(
        adi_dev,
        &mut ac1,
        &mut ac2,
        &mut ac3,
        &mut ac4,
    );
    assert!(count >= 1);
    assert_eq!(ac1, 1);

    // Retract via CTE pneumatic FFI
    vexDevicePneumaticCylinderSet(adi_dev, 0, false);
    vexDevicePneumaticCylinderPwmSet(adi_dev, 0, false, 80);
    {
        let mut w = world().lock().unwrap();
        for _ in 0..50 {
            w.physics.step(0.001, false);
        }
        assert!(!w.physics.pneumatics.cylinders[0].valve_extended);
        assert_eq!(w.physics.pneumatics.cylinders[0].actuation_count, 2);
    }
}

#[test]
fn motor_control_taring_and_fault_flags() {
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    ensure_test_spec_env();
    let motor_dev = handle_from_index(10); // Smart port 11 (Blue drive motor in placeholder_tank)
    {
        let mut w = world().lock().unwrap();
        let m = &mut w.physics.motors[10];
        *m = ozton_sim_core::motor::MotorState::new(MotorGearset::Blue);
    }

    // Gearset & encoder units
    assert_eq!(
        vexDeviceMotorGearingGet(motor_dev),
        V5MotorGearset::kMotorGearSet_06
    );
    vexDeviceMotorEncoderUnitsSet(motor_dev, V5MotorEncoderUnits::kMotorEncoderDegrees);
    assert_eq!(
        vexDeviceMotorEncoderUnitsGet(motor_dev),
        V5MotorEncoderUnits::kMotorEncoderDegrees
    );

    // Tare position in degrees & read back in degrees and raw ticks (Blue = 300 ticks/rev)
    vexDeviceMotorPositionSet(motor_dev, 180.0);
    assert!((vexDeviceMotorPositionGet(motor_dev) - 180.0).abs() < 1e-6);
    let mut ts = 0u32;
    let raw = unsafe { vexDeviceMotorPositionRawGet(motor_dev, &mut ts) };
    assert_eq!(raw, 150);
    assert!(ts >= 1);

    vexDeviceMotorPositionReset(motor_dev);
    assert!(vexDeviceMotorPositionGet(motor_dev).abs() < 1e-6);

    // Voltage, velocity, servo, relative/absolute targets, brake modes
    vexDeviceMotorBrakeModeSet(motor_dev, V5MotorBrakeMode::kV5MotorBrakeModeHold);
    assert_eq!(
        vexDeviceMotorBrakeModeGet(motor_dev),
        V5MotorBrakeMode::kV5MotorBrakeModeHold
    );

    vexDeviceMotorVoltageSet(motor_dev, 8500);
    assert_eq!(
        vexDeviceMotorModeGet(motor_dev),
        V5MotorControlMode::kMotorControlModeUNDEFINED
    );

    vexDeviceMotorVelocitySet(motor_dev, 450);
    assert_eq!(
        vexDeviceMotorModeGet(motor_dev),
        V5MotorControlMode::kMotorControlModeVELOCITY
    );
    vexDeviceMotorVelocityUpdate(motor_dev, 10);
    assert_eq!(vexDeviceMotorVelocityGet(motor_dev), 450);

    vexDeviceMotorServoTargetSet(motor_dev, 90.0);
    assert_eq!(
        vexDeviceMotorModeGet(motor_dev),
        V5MotorControlMode::kMotorControlModeSERVO
    );
    assert!((vexDeviceMotorTargetGet(motor_dev) - 90.0).abs() < 1e-6);

    vexDeviceMotorPositionSet(motor_dev, 100.0);
    vexDeviceMotorRelativeTargetSet(motor_dev, 45.0, 200);
    assert_eq!(
        vexDeviceMotorModeGet(motor_dev),
        V5MotorControlMode::kMotorControlModePROFILE
    );
    vexDeviceMotorVelocityUpdate(motor_dev, 5);
    assert_eq!(vexDeviceMotorModeGet(motor_dev), V5MotorControlMode::kMotorControlModePROFILE);
    assert_eq!(vexDeviceMotorVelocityGet(motor_dev), 5);
    assert!((vexDeviceMotorTargetGet(motor_dev) - 145.0).abs() < 1e-6);

    vexDeviceMotorAbsoluteTargetSet(motor_dev, 360.0, 300);
    assert!((vexDeviceMotorTargetGet(motor_dev) - 360.0).abs() < 1e-6);

    // Verify EXP gearset cannot be overwritten to Red/Blue
    let exp_dev = handle_from_index(12); // Port 13
    {
        let mut w = world().lock().unwrap();
        w.physics.motors[12] = ozton_sim_core::motor::MotorState::new(MotorGearset::Exp);
        w.physics.motors[12].temperature_c = 60.0;
        w.physics.motors[12].current_a = 1.25;
        w.physics.motors[12].current_limit_ma = 1200;
    }
    vexDeviceMotorGearingSet(exp_dev, V5MotorGearset::kMotorGearSet_36);
    assert_eq!(
        vexDeviceMotorGearingGet(exp_dev),
        V5MotorGearset::kMotorGearSet_18
    );
    assert!(vexDeviceMotorOverTempFlagGet(exp_dev));
    assert!(vexDeviceMotorCurrentLimitFlagGet(exp_dev));
    assert_eq!(vexDeviceMotorFaultsGet(exp_dev), 0x05);

    // Clean up mode
    let mut w = world().lock().unwrap();
    w.physics.motors[10].mode = MotorControlMode::Off;
    w.physics.motors[12] = ozton_sim_core::motor::MotorState::new(MotorGearset::Green);
}

#[test]
fn sensor_ffi_reads_from_physics_world_sensors() {
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    ensure_test_spec_env();
    {
        let mut w = world().lock().unwrap();
        if let Some(imu) = &mut w.physics.sensors.imu {
            imu.heading_zero_rad = 0.0;
            imu.sampled_heading_rad = core::f64::consts::FRAC_PI_2;
            imu.pitch_rad = 0.1;
            imu.roll_rad = -0.05;
            imu.gyro_dps = [1.0, 2.0, 90.0];
            imu.accel_g = [0.1, -0.2, 1.0];
            imu.ready_timestamp_ms = 42;
        }
        w.physics.sensors.opticals.insert(
            6,
            ozton_sim_core::physics::OpticalSensorState {
                port: 6,
                hue_deg: 120.0,
                saturation: 1.0,
                brightness: 0.8,
                proximity: 200,
                led_pwm: 50,
                timestamp_ms: 55,
            },
        );
        w.physics.sensors.gps.insert(
            7,
            ozton_sim_core::physics::GpsSensorState {
                port: 7,
                x_m: 0.75,
                y_m: -0.5,
                heading_deg: 270.0,
                status: 1,
                timestamp_ms: 66,
            },
        );
        w.physics.sensors.rotations.insert(
            17,
            ozton_sim_core::physics::RotationSensorState {
                port: 17,
                position_cdeg: 4500,
                velocity_cdeg_s: 1800,
                offset_cdeg: 0.0,
                reverse: false,
                timestamp_ms: 77,
            },
        );
    }

    // IMU (+PI/2 CCW -> -90 deg CW / 270 deg wrapped)
    let imu_dev = handle_from_index(14);
    assert!((vexDeviceImuHeadingGet(imu_dev) + 90.0).abs() < 1e-6);
    assert!((vexDeviceImuDegreesGet(imu_dev) - 270.0).abs() < 1e-6);
    assert_eq!(vexDeviceGetTimestamp(imu_dev), 42);
    let mut quat = V5_DeviceImuQuaternion::default();
    unsafe { vexDeviceImuQuaternionGet(imu_dev, &mut quat) };
    let norm = (quat.a * quat.a + quat.b * quat.b + quat.c * quat.c + quat.d * quat.d).sqrt();
    assert!((norm - 1.0).abs() < 1e-9);
    let mut att = V5_DeviceImuAttitude::default();
    unsafe { vexDeviceImuAttitudeGet(imu_dev, &mut att) };
    assert!((att.yaw - 270.0).abs() < 1e-6);
    let mut gyro = V5_DeviceImuRaw::default();
    let mut accel = V5_DeviceImuRaw::default();
    unsafe {
        vexDeviceImuRawGyroGet(imu_dev, &mut gyro);
        vexDeviceImuRawAccelGet(imu_dev, &mut accel);
    }
    assert_eq!([gyro.x, gyro.y, gyro.z], [1.0, 2.0, 90.0]);
    assert_eq!([accel.x, accel.y, accel.z], [0.1, -0.2, 1.0]);

    // Optical
    let opt_dev = handle_from_index(5);
    assert_eq!(vexDeviceOpticalHueGet(opt_dev), 120.0);
    assert_eq!(vexDeviceOpticalSatGet(opt_dev), 1.0);
    assert_eq!(vexDeviceOpticalBrightnessGet(opt_dev), 0.8);
    assert_eq!(vexDeviceOpticalProximityGet(opt_dev), 200);
    assert_eq!(vexDeviceOpticalLedPwmGet(opt_dev), 50);
    vexDeviceOpticalLedPwmSet(opt_dev, 85);
    assert_eq!(vexDeviceOpticalLedPwmGet(opt_dev), 85);
    let mut rgb = V5_DeviceOpticalRgb::default();
    vexDeviceOpticalRgbGet(opt_dev, &mut rgb);
    assert!(rgb.green > 0.79 && rgb.red < 1e-6 && rgb.blue < 1e-6);
    assert_eq!(vexDeviceGetTimestamp(opt_dev), 55);

    // GPS
    let gps_dev = handle_from_index(6);
    assert_eq!(vexDeviceGpsHeadingGet(gps_dev), 270.0);
    assert_eq!(vexDeviceGpsDegreesGet(gps_dev), 270.0);
    assert_eq!(vexDeviceGpsStatusGet(gps_dev), 1);
    assert_eq!(vexDeviceGetTimestamp(gps_dev), 66);
    let mut gps_att = V5_DeviceGpsAttitude::default();
    vexDeviceGpsAttitudeGet(gps_dev, &mut gps_att, false);
    assert_eq!({ gps_att.position_x }, 0.75);
    assert_eq!({ gps_att.position_y }, -0.5);
    let mut gps_quat = V5_DeviceGpsQuaternion::default();
    vexDeviceGpsQuaternionGet(gps_dev, &mut gps_quat);
    let qn = (gps_quat.x * gps_quat.x
        + gps_quat.y * gps_quat.y
        + gps_quat.z * gps_quat.z
        + gps_quat.w * gps_quat.w)
        .sqrt();
    assert!((qn - 1.0).abs() < 1e-9);
    let mut gps_gyro = V5_DeviceGpsRaw::default();
    let mut gps_accel = V5_DeviceGpsRaw::default();
    vexDeviceGpsRawGyroGet(gps_dev, &mut gps_gyro);
    vexDeviceGpsRawAccelGet(gps_dev, &mut gps_accel);
    assert_eq!({ gps_gyro.z }, 90.0);
    assert_eq!({ gps_accel.z }, 1.0);

    // Rotation sensor
    let rot_dev = handle_from_index(16);
    assert_eq!(vexDeviceAbsEncPositionGet(rot_dev), 4500);
    assert_eq!(vexDeviceAbsEncAngleGet(rot_dev), 4500);
    vexDeviceAbsEncReverseFlagSet(rot_dev, true);
    assert!(vexDeviceAbsEncReverseFlagGet(rot_dev));
    vexDeviceAbsEncPositionSet(rot_dev, 37000);
    assert_eq!(vexDeviceAbsEncPositionGet(rot_dev), 37000);
    assert_eq!(vexDeviceAbsEncAngleGet(rot_dev), 1000);
    vexDeviceAbsEncReset(rot_dev);
    assert_eq!(vexDeviceAbsEncPositionGet(rot_dev), 0);
}

#[test]
fn ipc_command_decoding_roundtrips() {
    assert!(matches!(
        decode_command(CMD_SET_COMP, &[0x06]),
        Some(HubCommand::SetCompetition(0x06))
    ));
    assert!(matches!(
        decode_command(CMD_TOUCH, &[10, 0, 20, 0]),
        Some(HubCommand::Touch(10, 20))
    ));

    let mut pose_body = Vec::new();
    pose_body.extend_from_slice(&1.25f64.to_le_bytes());
    pose_body.extend_from_slice(&(-0.5f64).to_le_bytes());
    pose_body.extend_from_slice(&0.75f64.to_le_bytes());
    match decode_command(CMD_RESET_POSE, &pose_body) {
        Some(HubCommand::ResetPose(x, y, h)) => {
            assert_eq!((x, y, h), (1.25, -0.5, 0.75));
        }
        other => panic!("unexpected decode: {other:?}"),
    }

    let speed = SimSpeed::Scaled(4.0);
    match decode_command(CMD_SET_SPEED, &speed.encode()) {
        Some(HubCommand::SetSpeed(SimSpeed::Scaled(s))) => assert!((s - 4.0).abs() < 1e-4),
        other => panic!("unexpected speed: {other:?}"),
    }

    let ctrl = ControllerInput {
        id: 1,
        connected: true,
        left_x: -100,
        left_y: 80,
        right_x: 12,
        right_y: -34,
        buttons: btn::L1 | btn::B,
    };
    match decode_command(CMD_CONTROLLER, &ctrl.encode()) {
        Some(HubCommand::Controller(decoded)) => assert_eq!(decoded, ctrl),
        other => panic!("unexpected controller: {other:?}"),
    }

    let params = PhysicsParams {
        mass_kg: 7.25,
        ..PhysicsParams::default()
    };
    let params_json = serde_json::to_vec(&params).unwrap();
    match decode_command(CMD_LOAD_PARAMS, &params_json) {
        Some(HubCommand::LoadParams(p)) => assert!((p.mass_kg - 7.25).abs() < 1e-9),
        other => panic!("unexpected params: {other:?}"),
    }

    assert!(matches!(
        decode_command(CMD_RESET_WORLD, &[]),
        Some(HubCommand::ResetWorld)
    ));
    assert!(matches!(decode_command(CMD_QUIT, &[]), Some(HubCommand::Quit)));

    let (dx, dy, dh) = parse_pose_jitter("0.05, -0.10, 0.25");
    assert_eq!((dx, dy, dh), (0.05, -0.10, 0.25));
    let _unused = RotationTarget::MotorPort {
        motor_port: 1,
        ratio: 1.0,
    };
}

#[test]
fn brain_display_renders_shapes_and_text_into_framebuffer() {
    use ozton_sim_core::protocol::{
        DISPLAY_HEIGHT, DISPLAY_WIDTH, decode_display_rgba, encode_display_rgb565, rgb888_to_rgb565,
    };

    use crate::display::{
        snapshot_front_buffer, vexDisplayBackgroundColor, vexDisplayCircleFill,
        vexDisplayDoubleBufferDisable, vexDisplayErase, vexDisplayForegroundColor,
        vexDisplayLineDraw, vexDisplayPrintf, vexDisplayRectFill, vexDisplayRender,
        vexDisplayStringHeightGet, vexDisplayStringWidthGet, vexDisplayTextSize,
    };

    vexDisplayDoubleBufferDisable();
    vexDisplayBackgroundColor(0x10_18_24);
    vexDisplayErase();
    vexDisplayForegroundColor(0xE0_30_30);
    vexDisplayRectFill(10, 10, 110, 60);
    vexDisplayForegroundColor(0x20_E0_60);
    vexDisplayCircleFill(240, 120, 25);
    vexDisplayForegroundColor(0xFF_FF_FF);
    vexDisplayLineDraw(0, 200, 479, 200);
    vexDisplayTextSize(1, 3);
    let msg = c"Ozton Clawbot";
    let w = unsafe { vexDisplayStringWidthGet(msg.as_ptr()) };
    let h = unsafe { vexDisplayStringHeightGet(msg.as_ptr()) };
    assert!(
        w > 80 && h >= 14,
        "expected realistic text metrics, got {w}x{h}"
    );
    unsafe {
        vexDisplayPrintf(20, 24, 0, c"%s".as_ptr(), msg.as_ptr());
    }
    vexDisplayRender(false, false);

    let buf = snapshot_front_buffer();
    assert_eq!(
        buf.len(),
        usize::from(DISPLAY_WIDTH) * usize::from(DISPLAY_HEIGHT)
    );
    // Background pixel
    assert_eq!(
        buf[230 * usize::from(DISPLAY_WIDTH) + 470],
        rgb888_to_rgb565(0x10_18_24)
    );
    // Inside red rectangle (away from text)
    assert_eq!(
        buf[12 * usize::from(DISPLAY_WIDTH) + 12],
        rgb888_to_rgb565(0xE0_30_30)
    );
    // Center of green circle
    assert_eq!(
        buf[120 * usize::from(DISPLAY_WIDTH) + 240],
        rgb888_to_rgb565(0x20_E0_60)
    );
    // White pixels from rendered text
    let pixels = &buf;
    let text_white = (24..42)
        .flat_map(|y| (20..140).map(move |x| pixels[y * usize::from(DISPLAY_WIDTH) + x]))
        .filter(|&px| px == rgb888_to_rgb565(0xFF_FF_FF))
        .count();
    assert!(
        text_white > 40,
        "expected rendered glyph pixels, got {text_white}"
    );

    // Roundtrip through IPC display codec
    let wire = encode_display_rgb565(DISPLAY_WIDTH, DISPLAY_HEIGHT, &buf);
    let (dw, dh, rgba) = decode_display_rgba(&wire).expect("decode display frame");
    assert_eq!((dw, dh), (DISPLAY_WIDTH, DISPLAY_HEIGHT));
    assert_eq!(rgba.len(), buf.len() * 4);
}
