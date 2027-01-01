//! Executes the robot and field in 3D and provides the live simulation protocol.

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

// Session clients can use the same model types as the simulator.
pub use ozton_robot_model::*;

#[derive(Debug, thiserror::Error)]
pub enum SimulationError {
    #[error(transparent)]
    Model(#[from] ozton_robot_model::ModelError),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Game(#[from] ozton_game::simulation::GameError),
    #[error(transparent)]
    Persist(#[from] tempfile::PersistError),
    #[error("{0}")]
    Invalid(String),
}

impl From<String> for SimulationError {
    fn from(message: String) -> Self {
        Self::Invalid(message)
    }
}

impl From<&str> for SimulationError {
    fn from(message: &str) -> Self {
        Self::Invalid(message.into())
    }
}

/// Filesystem-backed sockets for local desktop IPC.
pub mod local_socket {
    #[cfg(unix)]
    pub use std::os::unix::net::{UnixListener, UnixStream};

    #[cfg(windows)]
    pub use uds_windows::{UnixListener, UnixStream};

    /// The Hub gives a robot this long to stop before terminating a wedged program.
    pub const STOP_GRACE: std::time::Duration = std::time::Duration::from_secs(2);

    /// Signal the end of telemetry and let the host close its command channel.
    /// Closing with unread commands can reset the socket and lose the final frames.
    pub fn finish_telemetry(mut stream: UnixStream) -> std::io::Result<()> {
        stream.shutdown(std::net::Shutdown::Write)?;
        stream.set_nonblocking(false)?;
        stream.set_read_timeout(Some(STOP_GRACE))?;
        std::io::copy(&mut stream, &mut std::io::sink())?;
        Ok(())
    }

    /// Use a short socket path when Unix has a long customized temp directory.
    pub fn temp_root() -> std::path::PathBuf {
        let path = std::env::temp_dir();
        #[cfg(unix)]
        if path.as_os_str().len() > 60 {
            return "/tmp".into();
        }
        path
    }
}
