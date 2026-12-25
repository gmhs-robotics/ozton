//! V5 SD functions backed by an explicitly selected host directory.

#[cfg(not(unix))]
mod absent;
#[cfg(unix)]
mod card;
#[cfg(unix)]
mod mounted;
#[cfg(unix)]
mod transfer;

#[cfg(not(unix))]
pub use absent::*;
#[cfg(unix)]
pub use mounted::*;
#[cfg(unix)]
pub use transfer::*;
