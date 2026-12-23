//! General-purpose 3D physics core, canonical Robot CAD bundle (`cad/robot.ozcad/`),
//! real V5 battery & motor models, omniwheel roller friction, and IPC protocol.

pub use components::electrical::{battery, motor};
pub mod competition;
pub mod components;
pub mod field;
pub mod fields;

pub mod physics;
pub mod protocol;
pub mod rng;
pub mod spec;
pub mod vex_specs;

pub use battery::{BatteryModelSpec, BatteryState};
pub use components::{BatteryComponent, BrainComponent};
pub use field::{
    Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry, FieldSpec,
    GamePieceKind, GamePieceSpec, GoalSpec, MatchMode, PinHalfColor, ScoreBreakdown, ToggleSpec,
    ToggleState,
};
pub use motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
pub use physics::{ChassisTruth, JointStateSnapshot, PhysicsWorld, SensorSnapshot};
pub use protocol::{
    ControllerInput, HubCommand, MotorStats, SimHardwareStats, SimSpeed, TruthSnapshot, WireJoint,
    WirePiece,
};
pub use rng::SimRng;
pub use spec::{
    BUNDLE_CONSTRAINTS_FILE, BUNDLE_DIR, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE,
    BUNDLE_OVERRIDES_FILE, BUNDLE_SCHEMA_VERSION, BatteryDeviceSpec, BodySpec, BrainDeviceSpec,
    BrainScreenSpec, BundleManifest, CadBatterySpec, CadBodySpec, CadBrainSpec, CadConnector,
    CadConstraints, CadGearMeta, CadGearRelation, CadModelSpec, CadMotorSpec, CadOverrides,
    CadRevoluteJoint, CadSensorKind, CadSensorSpec, CadWheelSpec, ColliderShape, ColliderSpec,
    ColliderSurface, ConnectionKind, DrivetrainOrigin, FootprintSpec, GearRelationOverride,
    GearSeries, JointKind, JointSpec, MechanicalConnectionSpec, MotorOverride, MotorSpec,
    OnshapeAssemblyId, OnshapeSource, PhysicsParams, RobotCadBundle, RotationalDofChain,
    RotationalDofMember, SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorOverride, SensorSpec,
    SimFidelity, SimRobotSpec, SpecError, SpecSource, StartPoseSpec, WheelFrictionOverride,
    WheelSurfaceKind, add_wheel_assembly, fit_custom_mesh_colliders, quat_from_z_to, quat_mul,
};
pub use vex_specs::{MassBreakdown, MassMode, MaterialKind};

pub mod local_socket;
