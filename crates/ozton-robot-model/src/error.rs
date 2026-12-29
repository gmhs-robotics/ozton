#[derive(Debug, thiserror::Error)]
#[error("{0}")]
pub struct ModelError(String);

impl From<String> for ModelError {
    fn from(message: String) -> Self {
        Self(message)
    }
}

impl From<&str> for ModelError {
    fn from(message: &str) -> Self {
        Self(message.into())
    }
}
