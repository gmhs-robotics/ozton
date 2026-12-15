//! General-purpose 3D physics core, robot/field specifications, scoring engine,
//! and IPC protocol for the Ozton VEX V5 robotics simulator.

pub mod field;
pub mod fields;
pub mod motor;
pub mod physics;
pub mod pneumatics;
pub mod protocol;
pub mod rng;
pub mod spec;

pub use field::{
    Alliance, CompetitionField, DynamicPieceState, FieldRegistry, FieldSpec, GamePieceKind,
    GamePieceSpec, GoalSpec, MatchMode, PinHalfColor, ScoreBreakdown, ToggleSpec, ToggleState,
};
pub use motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
pub use physics::{ChassisTruth, JointStateSnapshot, PhysicsWorld, SensorSnapshot};
pub use pneumatics::{CylinderState, PneumaticSystemState};
pub use protocol::{
    ControllerInput, HubCommand, SimSpeed, TruthSnapshot, WireJoint, WirePiece,
};
pub use rng::SimRng;
pub use spec::{
    BodySpec, BrainScreenSpec, CadModelSpec, ColliderShape, ColliderSpec, ColliderSurface,
    ConnectionKind, FootprintSpec, JointKind, JointSpec, MechanicalConnectionSpec, MechanicalNode,
    MotorSpec, PhysicsParams, PneumaticCylinderSpec, PneumaticSystemSpec, RotationTarget,
    SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorSpec, ShaftSpec, SimRobotSpec, SpecError,
    SpecSource, StartPoseSpec, WheelSurfaceKind, add_wheel_assembly, quat_from_z_to,
};
