#[derive(Debug, thiserror::Error)]
pub enum GameError {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Yaml(#[from] serde_yaml_ng::Error),
    #[error("{0}")]
    Rule(String),
}

impl From<String> for GameError {
    fn from(message: String) -> Self {
        Self::Rule(message)
    }
}

impl From<&str> for GameError {
    fn from(message: &str) -> Self {
        Self::Rule(message.into())
    }
}
