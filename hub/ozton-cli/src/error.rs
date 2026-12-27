#[derive(Debug, thiserror::Error)]
pub enum CommandError {
    #[error(transparent)]
    Game(#[from] ozton_sim_core::GameError),
    #[error(transparent)]
    Optimization(#[from] ozton_sim_opt::OptError),
    #[error(transparent)]
    Mcp(#[from] Box<rmcp::service::ServerInitializeError>),
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Analysis(#[from] ozton_analysis::AnalysisError),
    #[error(transparent)]
    Workspace(#[from] ozton_workspace::WorkspaceError),
    #[error(transparent)]
    Simulation(#[from] ozton_sim_core::SimulationError),
    #[error(transparent)]
    Spec(#[from] ozton_sim_core::SpecError),
    #[error(transparent)]
    Description(#[from] ozton_robot::DescriptionError),
    #[error(transparent)]
    Import(#[from] ozton_sim_onshape::ImportError),
    #[error("{0}")]
    InvalidArgument(String),
}

impl From<String> for CommandError {
    fn from(message: String) -> Self {
        Self::InvalidArgument(message)
    }
}

impl From<&str> for CommandError {
    fn from(message: &str) -> Self {
        Self::InvalidArgument(message.into())
    }
}
