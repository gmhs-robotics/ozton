#[derive(Debug, thiserror::Error)]
pub enum WorkspaceError {
    #[error(transparent)]
    Game(#[from] ozton_simulator::GameError),
    #[error(transparent)]
    SimulationRun(#[from] ozton_simulation_runner::RunError),
    #[error(transparent)]
    Spec(#[from] ozton_robot_model::SpecError),
    #[error(transparent)]
    Description(#[from] ozton_robot::DescriptionError),
    #[error(transparent)]
    Import(#[from] ozton_onshape_import::ImportError),

    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Analysis(#[from] ozton_analysis::AnalysisError),
    #[error(transparent)]
    Simulation(#[from] ozton_simulator::SimulationError),
    #[error("{0}")]
    InvalidRequest(String),
}

impl From<String> for WorkspaceError {
    fn from(message: String) -> Self {
        Self::InvalidRequest(message)
    }
}

impl From<&str> for WorkspaceError {
    fn from(message: &str) -> Self {
        Self::InvalidRequest(message.into())
    }
}
