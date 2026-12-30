//! Shared visual assets and recorded scene data in metres, X right, Y forward, Z up.
pub mod field_map;

#[cfg(feature = "rendering")]
mod error;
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
