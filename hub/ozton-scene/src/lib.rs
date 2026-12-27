//! Shared visual assets and recorded scene data in metres, X right, Y forward, Z up.
mod error;
pub use error::SceneError;

pub mod cad;
pub mod materials;
pub mod texture;
pub const PREVIEW_ATLAS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/surfaces.rgba"));
pub mod articulation;
pub mod field;
pub mod field_map;
pub mod poses;
pub mod replay;
pub mod simulation;
