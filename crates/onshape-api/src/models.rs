//! Response models used by the CAD import endpoints.
mod assembly;
mod features;
mod mass;

pub use assembly::*;
pub use features::*;
pub use mass::*;

pub type V = [f64; 3];
pub type Matrix = [f64; 16];
pub const ID: Matrix = [
    1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
];
