#[derive(Debug, thiserror::Error)]
pub enum AnalysisError {
    #[error(transparent)]
    Clock(#[from] std::time::SystemTimeError),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Simulation(#[from] ozton_simulator::SimulationError),
    #[error(transparent)]
    Spec(#[from] ozton_robot_model::SpecError),
    #[error(transparent)]
    Description(#[from] ozton_robot::DescriptionError),
    #[error(transparent)]
    V5(#[from] ozton_v5::V5Error),
    #[error(transparent)]
    TomlDecode(#[from] toml::de::Error),
    #[error("{0}")]
    Invalid(String),
}

impl From<String> for AnalysisError {
    fn from(message: String) -> Self {
        Self::Invalid(message)
    }
}

impl From<&str> for AnalysisError {
    fn from(message: &str) -> Self {
        Self::Invalid(message.into())
    }
}
