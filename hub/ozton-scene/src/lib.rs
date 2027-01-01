//! Shared visual assets and recorded scene data in metres, X right, Y forward, Z up.
pub mod field_map;

#[cfg(feature = "rendering")]
mod error {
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
}
#[cfg(feature = "rendering")]
pub use error::SceneError;
#[cfg(feature = "rendering")]
pub mod cad;
#[cfg(feature = "rendering")]
pub mod materials;
#[cfg(feature = "rendering")]
pub mod texture;
#[cfg(feature = "rendering")]
pub const FIELD_WEAR: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/wear.r8"));
#[cfg(feature = "rendering")]
pub const PREVIEW_ATLAS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/surfaces.rgba"));
#[cfg(feature = "rendering")]
pub mod articulation;
#[cfg(feature = "rendering")]
pub mod field;
#[cfg(feature = "rendering")]
pub mod poses;
#[cfg(feature = "rendering")]
pub mod reconstruction;
#[cfg(feature = "rendering")]
pub mod replay;
#[cfg(feature = "rendering")]
pub mod resolution;
#[cfg(feature = "rendering")]
pub mod simulation;
