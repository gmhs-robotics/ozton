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
