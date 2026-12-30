//! Executes the robot and field in 3D and provides the live simulation protocol.

mod error;
pub use error::SimulationError;
pub mod behavior;
pub mod competition;
pub use games as fields;
pub use materials::{ContactMaterial, FrictionPair, friction_between};
pub use ozton_game::simulation::{GameError, field, games};
pub use ozton_rigid_body::{materials, rng};

pub mod physics;
pub mod protocol;
pub mod recording;

pub use field::{
    Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry, FieldSpec,
    GamePieceKind, GamePieceSpec, GoalSpec, MatchMode, PinHalfColor, ScoreRecord, ToggleSpec,
    ToggleState,
};
pub use physics::{ChassisTruth, JointStateSnapshot, PhysicsWorld, SensorSnapshot};
pub use protocol::{
    ControllerInput, HubCommand, SimHardwareStats, SimSpeed, TruthSnapshot, WireJoint, WirePiece,
};
pub use rng::SimRng;
pub mod launch;
pub mod local_socket;

// Session clients can use the same model types as the simulator.
pub use ozton_robot_model::*;
