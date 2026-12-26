//! Unit tests for `SimWorld`, dynamic port discovery, real V5 battery FFI, motor/rotation FFI,
//! and IPC command decoding.

use std::sync::Mutex;

use ozton_sim_core::{
    BatteryDeviceSpec, BatteryModelSpec, BodySpec, BrainDeviceSpec, ColliderShape, ColliderSpec,
    ColliderSurface, DrivetrainOrigin, FootprintSpec, MotorGearset, MotorSpec, PhysicsParams,
    SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorSpec, SimRobotSpec, SpecSource, WheelSurfaceKind,
    add_wheel_assembly,
    protocol::{
        CMD_CONTROLLER, CMD_QUIT, CMD_RESET_POSE, CMD_SET_COMP, CMD_SET_SPEED, CMD_TOUCH,
        ControllerInput, HubCommand, SimSpeed, btn, decode_command,
    },
};
use vex_sdk::{V5_DeviceType, V5MotorBrakeMode, V5MotorEncoderUnits, V5MotorGearset};

use super::{
    INTERNAL_ADI_PORT, handle_from_index, port_device_type_for_spec, startup::parse_pose_jitter,
};
use crate::{
    battery::{
        vexBatteryCapacityGet, vexBatteryCurrentGet, vexBatteryTemperatureGet, vexBatteryVoltageGet,
    },
    motor::{
        vexDeviceMotorBrakeModeGet, vexDeviceMotorBrakeModeSet, vexDeviceMotorEncoderUnitsGet,
        vexDeviceMotorEncoderUnitsSet, vexDeviceMotorGearingGet, vexDeviceMotorGearingSet,
        vexDeviceMotorPositionGet, vexDeviceMotorPositionSet, vexDeviceMotorVoltageSet,
    },
};

static FFI_TEST_LOCK: Mutex<()> = Mutex::new(());

fn test_drivetrain_spec() -> SimRobotSpec {
    let mut bodies = vec![BodySpec {
        id: "chassis".into(),
        name: "Chassis".into(),
        is_chassis: true,
        mass_kg: 2.5,
        com_local_m: [0.0, 0.0, 0.05],
        inertia_diag_kg_m2: [0.03, 0.05, 0.07],
        initial_pos_local_m: [0.0; 3],
        initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0, 0.0, 0.06],
            local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            shape: ColliderShape::Box {
                half_extents_m: [0.15, 0.16, 0.03],
            },
            material: None,
            restitution: 0.1,
            is_sensor: false,
            surface: ColliderSurface::Standard,
            occurrence: Vec::new(),
            optically_clear: false,
        }],
        mesh_node: None,
    }];
    let mut joints = Vec::new();
    let r = 0.034925;
    let j_left = add_wheel_assembly(
        &mut bodies,
        &mut joints,
        "left",
        "Left",
        "chassis",
        [-0.164, 0.0, r],
        [-1.0, 0.0, 0.0],
        r,
        0.023,
        0.09,
        ColliderSurface::AnisotropicWheel {
            kind: WheelSurfaceKind::Omni,
            spin_axis_local: [-1.0, 0.0, 0.0],
            radius_m: r,
        },
    );
    let j_right = add_wheel_assembly(
        &mut bodies,
        &mut joints,
        "right",
        "Right",
        "chassis",
        [0.164, 0.0, r],
        [-1.0, 0.0, 0.0],
        r,
        0.023,
        0.09,
        ColliderSurface::AnisotropicWheel {
            kind: WheelSurfaceKind::Omni,
            spin_axis_local: [-1.0, 0.0, 0.0],
            radius_m: r,
        },
    );
    SimRobotSpec {
        components: Default::default(),
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: "Test Bot".into(),
        source: SpecSource::Custom,
        drivetrain_origin: DrivetrainOrigin::default(),
        footprint: FootprintSpec::default(),
        physics: PhysicsParams::default(),
        brain: Some(BrainDeviceSpec::default()),
        battery: Some(BatteryDeviceSpec {
            model: BatteryModelSpec::default(),
            ..Default::default()
        }),
        bodies,
        joints,
        motors: vec![
            MotorSpec {
                id: "m_left".into(),
                name: "Left Motor".into(),
                port: 1,
                gearset: MotorGearset::Blue,
                reversed: false,
                firmware_reversed: false,
                joint_id: Some(j_left.clone()),
            },
            MotorSpec {
                id: "m_right".into(),
                name: "Right Motor".into(),
                port: 2,
                gearset: MotorGearset::Exp,
                reversed: false,
                firmware_reversed: true,
                joint_id: Some(j_right),
            },
        ],
        connections: Vec::new(),
        sensors: vec![
            SensorSpec {
                id: "imu".into(),
                name: "IMU".into(),
                port: 10,
                body_id: "chassis".into(),
                mount_m: [0.0; 3],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Imu,
            },
            SensorSpec {
                id: "rot".into(),
                name: "Shaft Rotation".into(),
                port: 11,
                body_id: "chassis".into(),
                mount_m: [0.0; 3],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Rotation {
                    joint_id: j_left,
                    revs_per_rad: 1.0 / core::f64::consts::TAU,
                },
            },
            SensorSpec {
                id: "dist".into(),
                name: "Front Distance".into(),
                port: 12,
                body_id: "chassis".into(),
                mount_m: [0.0, 0.16, 0.06],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Distance,
            },
        ],
        cad: None,
        start_poses: Default::default(),
    }
}

#[test]
fn resetting_rotation_position_preserves_absolute_shaft_angle() {
    use crate::abs_enc::absolute_angle;

    let mut physics =
        ozton_sim_core::PhysicsWorld::new(test_drivetrain_spec(), "empty", (0., 0., 0.), 1)
            .unwrap();
    let port = 11;
    physics
        .sensors
        .rotations
        .get_mut(&port)
        .unwrap()
        .position_cdeg = -45_000;
    for position in [0, 1_234, i32::MAX, i32::MIN] {
        physics.set_rotation_position_cdeg(port, position);
        let sample = &physics.sensors.rotations[&port];
        assert_eq!(sample.position_cdeg, position);
        assert_eq!(absolute_angle(*sample), 27_000);
    }
}

#[test]
fn discovers_smart_port_device_types() {
    let spec = test_drivetrain_spec();
    assert_eq!(
        port_device_type_for_spec(&spec, 1),
        V5_DeviceType::kDeviceTypeMotorSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 2),
        V5_DeviceType::kDeviceTypeMotorSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 10),
        V5_DeviceType::kDeviceTypeImuSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 11),
        V5_DeviceType::kDeviceTypeAbsEncSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 12),
        V5_DeviceType::kDeviceTypeDistanceSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, 20),
        V5_DeviceType::kDeviceTypeNoSensor
    );
    assert_eq!(
        port_device_type_for_spec(&spec, INTERNAL_ADI_PORT),
        V5_DeviceType::kDeviceTypeAdiSensor
    );
}

#[test]
fn parses_pose_jitter_and_decodes_ipc_commands() {
    assert_eq!(parse_pose_jitter("0.02, -0.03, 0.1"), (0.02, -0.03, 0.1));
    assert_eq!(parse_pose_jitter("bad"), (0.0, 0.0, 0.0));

    assert!(matches!(
        decode_command(CMD_SET_COMP, &[0x06]),
        Some(HubCommand::SetCompetition(0x06))
    ));
    let mut touch = Vec::new();
    touch.extend_from_slice(&120i16.to_le_bytes());
    touch.extend_from_slice(&60i16.to_le_bytes());
    assert!(matches!(
        decode_command(CMD_TOUCH, &touch),
        Some(HubCommand::Touch(120, 60))
    ));
    let mut pose = Vec::new();
    pose.extend_from_slice(&1.0f64.to_le_bytes());
    pose.extend_from_slice(&2.0f64.to_le_bytes());
    pose.extend_from_slice(&0.5f64.to_le_bytes());
    assert!(matches!(
        decode_command(CMD_RESET_POSE, &pose),
        Some(HubCommand::ResetPose(..))
    ));
    assert!(matches!(
        decode_command(CMD_SET_SPEED, &SimSpeed::Sprint.encode()),
        Some(HubCommand::SetSpeed(SimSpeed::Sprint))
    ));
    let input = ControllerInput {
        id: 0,
        connected: true,
        left_x: 10,
        left_y: 100,
        right_x: -20,
        right_y: 0,
        buttons: btn::A,
    };
    assert!(matches!(
        decode_command(CMD_CONTROLLER, &input.encode()),
        Some(HubCommand::Controller(c)) if c == input
    ));
    assert!(matches!(
        decode_command(CMD_QUIT, &[]),
        Some(HubCommand::Quit)
    ));
}

#[test]
fn battery_and_motor_ffi_smoke_without_panic() {
    let _guard = FFI_TEST_LOCK.lock().unwrap();
    // Ensure handle helpers and basic FFI symbols are wired cleanly without panicking.
    let dev = handle_from_index(0);
    assert!(!dev.is_null());
    let _ = (
        vexBatteryVoltageGet as extern "C" fn() -> i32,
        vexBatteryCurrentGet as extern "C" fn() -> i32,
        vexBatteryTemperatureGet as extern "C" fn() -> f64,
        vexBatteryCapacityGet as extern "C" fn() -> f64,
        vexDeviceMotorBrakeModeGet as extern "C" fn(_) -> V5MotorBrakeMode,
        vexDeviceMotorBrakeModeSet as extern "C" fn(_, V5MotorBrakeMode),
        vexDeviceMotorEncoderUnitsGet as extern "C" fn(_) -> V5MotorEncoderUnits,
        vexDeviceMotorEncoderUnitsSet as extern "C" fn(_, V5MotorEncoderUnits),
        vexDeviceMotorGearingGet as extern "C" fn(_) -> V5MotorGearset,
        vexDeviceMotorGearingSet as extern "C" fn(_, V5MotorGearset),
        vexDeviceMotorPositionGet as extern "C" fn(_) -> f64,
        vexDeviceMotorPositionSet as extern "C" fn(_, f64),
        vexDeviceMotorVoltageSet as extern "C" fn(_, i32),
    );
}
