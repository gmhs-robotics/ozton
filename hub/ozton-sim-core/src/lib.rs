//! General-purpose 3D physics core, canonical Robot CAD bundle (`cad/robot.ozcad/`),
//! real V5 battery & motor models, omniwheel roller friction, and IPC protocol.

pub use components::electrical::{battery, motor};
pub mod behavior;
pub mod competition;
pub mod components;
pub use ozton_field::simulation::{field, games};
pub mod hardware;
pub use games as fields;
pub use ozton_physics::{materials, rng};
#[cfg(test)]
mod contact_tests;
pub use materials::{ContactMaterial, FrictionPair, friction_between};

#[cfg(test)]
mod field_tests;
mod inspection;
pub mod physics;
pub mod protocol;
pub mod spec;
pub mod vex_specs;

pub use battery::{BatteryModelSpec, BatteryState};
pub use components::{
    BatteryComponent, BrainComponent,
    polycarbonate::{Polycarbonate, PolycarbonateFinish},
};
pub use field::{
    Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry, FieldSpec,
    GamePieceKind, GamePieceSpec, GoalSpec, MatchMode, PinHalfColor, ScoreBreakdown, ToggleSpec,
    ToggleState,
};
pub use motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
pub use physics::{ChassisTruth, JointStateSnapshot, PhysicsWorld, SensorSnapshot};
pub use protocol::{
    ControllerInput, HubCommand, SimHardwareStats, SimSpeed, TruthSnapshot, WireJoint, WirePiece,
};
pub use rng::SimRng;
pub use spec::{
    Attachment, AutoConnectReport, BUNDLE_DIR, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE,
    BUNDLE_SCHEMA_VERSION, BatteryDeviceSpec, BodySpec, BrainDeviceSpec, BrainScreenSpec,
    BundleManifest, CadBatterySpec, CadBodySpec, CadBrainSpec, CadConnector, CadConstraints,
    CadGearMeta, CadGearRelation, CadGroup, CadHardware, CadModelSpec, CadMotorSpec, CadOverrides,
    CadRevoluteJoint, CadSensorKind, CadSensorSpec, CadWheelSpec, ColliderShape, ColliderSpec,
    ColliderSurface, ConnectionKind, DrivetrainOrigin, FootprintSpec, GearRelationOverride,
    GearSeries, GroupMember, HardwareComponent, JointKind, JointSpec, MechanicalConnectionSpec,
    MotorOverride, MotorSpec, OnshapeAssemblyId, OnshapeSource, OztonConnectorKind,
    OztonConnectorTag, PhysicsParams, RobotCadBundle, RotationalDofChain, RotationalDofMember,
    SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorOverride, SensorSpec, SimFidelity, SimRobotSpec,
    SpecError, SpecSource, StartPoseSpec, WheelFrictionOverride, WheelSurfaceKind,
    add_wheel_assembly, fit_custom_mesh_colliders, load_project_description,
    project_description_path, quat_from_z_to, quat_mul,
};
pub use vex_specs::{MassBreakdown, MassMode, MaterialKind};

pub mod launch;
pub mod local_socket;

/// Engineering defaults compiled from the checked-in simulator catalog.
pub mod engineering {
    pub use ozton_physics::imu;
    include!(concat!(env!("OUT_DIR"), "/parameters.rs"));
    pub use ozton_field::catalog::{field, loader, override_field, perimeter, toggle};
    include!(concat!(env!("OUT_DIR"), "/sensor_parameters.rs"));
}
