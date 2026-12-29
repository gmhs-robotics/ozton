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
