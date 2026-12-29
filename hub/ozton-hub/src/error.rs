#[derive(Debug, thiserror::Error)]
pub(crate) enum HubError {
    #[error(transparent)]
    Poll(#[from] wgpu::PollError),
    #[error(transparent)]
    Map(#[from] wgpu::MapRangeError),
    #[error(transparent)]
    Buffer(#[from] wgpu::BufferAsyncError),
    #[error(transparent)]
    Receive(#[from] std::sync::mpsc::RecvError),
    #[error(transparent)]
    Adapter(#[from] wgpu::RequestAdapterError),
    #[error(transparent)]
    Device(#[from] wgpu::RequestDeviceError),
    #[error(transparent)]
    Serial(#[from] vex_v5_serial::serial::SerialError),
    #[error(transparent)]
    Game(#[from] ozton_simulator::GameError),
    #[error(transparent)]
    SimulationRun(#[from] ozton_simulation_runner::RunError),
    #[error(transparent)]
    Address(#[from] std::net::AddrParseError),
    #[error(transparent)]
    Pdf(#[from] pdf_oxide::Error),
    #[error(transparent)]
    Gltf(#[from] gltf::Error),
    #[error(transparent)]
    Random(#[from] getrandom::Error),
    #[error(transparent)]
    Format(#[from] std::fmt::Error),
    #[error(transparent)]
    Deployment(#[from] crate::app::v5::Blocked),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Analysis(#[from] ozton_analysis::AnalysisError),
    #[error(transparent)]
    Workspace(#[from] ozton_workspace::WorkspaceError),
    #[error(transparent)]
    Simulation(#[from] ozton_simulator::SimulationError),
    #[error(transparent)]
    Spec(#[from] ozton_robot_model::SpecError),
    #[error(transparent)]
    Model(#[from] ozton_robot_model::ModelError),
    #[error(transparent)]
    Description(#[from] ozton_robot::DescriptionError),
    #[error(transparent)]
    Import(#[from] ozton_onshape_import::ImportError),
    #[error(transparent)]
    V5(#[from] ozton_v5::V5Error),
    #[error(transparent)]
    Scene(#[from] ozton_scene::SceneError),
    #[error("Invalid theme TOML: {0}")]
    TomlDecode(#[from] toml::de::Error),
    #[error(transparent)]
    TomlEncode(#[from] toml::ser::Error),
    #[error(transparent)]
    Persist(#[from] tempfile::PersistError),
    #[error("{0}")]
    Message(String),
}

impl From<String> for HubError {
    fn from(message: String) -> Self {
        Self::Message(message)
    }
}

impl From<&str> for HubError {
    fn from(message: &str) -> Self {
        Self::Message(message.into())
    }
}
