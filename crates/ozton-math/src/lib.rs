//! Math utilities & types.

#![no_std]
#![cfg_attr(
    all(target_arch = "arm", target_os = "vexos"),
    feature(core_float_math)
)]
extern crate alloc;

pub mod control;
pub mod curve;
pub mod following;
pub mod geometry;
pub mod localization;
mod numeric {
    //! Scalar math primitives with portable fallbacks.

    /// Correctly rounded square root. The V5 target has a hardware VFP square
    /// root instruction; the core intrinsic permits LLVM to select it directly.
    /// Other targets retain the existing no-std libm implementation.
    #[inline]
    pub(crate) fn sqrt(value: f64) -> f64 {
        #[cfg(all(target_arch = "arm", target_os = "vexos"))]
        {
            core::f64::math::sqrt(value)
        }
        #[cfg(not(all(target_arch = "arm", target_os = "vexos")))]
        {
            libm::sqrt(value)
        }
    }
}
pub mod path;
pub mod units;

pub use uom;
/// Scales down the values in an array so that none exceed a given maximum magnitude.
///
/// This function checks the element with the largest absolute value in the input array.
/// If that magnitude is greater than `max`, all elements are uniformly scaled down so
/// that the largest magnitude equals `max`. If all elements are already within the limit,
/// the array is unchanged.
///
/// For example, `desaturate([3.0, -4.0, 1.0], 2.0)` returns `[1.5, -2.0, 0.5]`.
pub fn desaturate<const N: usize>(values: [f64; N], max: f64) -> [f64; N] {
    let largest_magnitude = values.iter().map(|v| v.abs()).fold(0.0, f64::max);

    if largest_magnitude > max {
        values.map(|v| v * max / largest_magnitude)
    } else {
        values
    }
}
