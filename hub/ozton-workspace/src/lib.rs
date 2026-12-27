//! Shared recording operations and local communication between Hub frontends.
mod error;
pub use error::WorkspaceError;

pub mod instance;
pub mod onshape;
pub mod session;
