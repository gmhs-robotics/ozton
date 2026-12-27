#[derive(Debug, thiserror::Error)]
pub enum WorkspaceError {
    #[error(transparent)]
    Game(#[from] ozton_sim_core::GameError),
    #[error(transparent)]
    Optimization(#[from] ozton_sim_opt::OptError),
    #[error(transparent)]
    Spec(#[from] ozton_sim_core::SpecError),
    #[error(transparent)]
    Description(#[from] ozton_robot::DescriptionError),
    #[error(transparent)]
    Import(#[from] ozton_sim_onshape::ImportError),

    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Analysis(#[from] ozton_analysis::AnalysisError),
    #[error(transparent)]
    Simulation(#[from] ozton_sim_core::SimulationError),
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
