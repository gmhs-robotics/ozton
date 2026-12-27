#[derive(Debug, thiserror::Error)]
pub enum SceneError {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Game(#[from] ozton_game::simulation::GameError),
    #[error(transparent)]
    Gltf(#[from] gltf::Error),
    #[error("{0}")]
    Invalid(String),
}

impl From<String> for SceneError {
    fn from(message: String) -> Self {
        Self::Invalid(message)
    }
}

impl From<&str> for SceneError {
    fn from(message: &str) -> Self {
        Self::Invalid(message.into())
    }
}
