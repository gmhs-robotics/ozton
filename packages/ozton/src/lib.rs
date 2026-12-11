//! Ozton's programmed competition framework.

#![cfg_attr(docsrs, feature(doc_cfg))]

pub use ozton_assist as assist;
pub use ozton_diagnostics as diagnostics;
pub use ozton_drivetrain as drivetrain;
pub use ozton_localization as localization;
pub use ozton_localization::field::Alliance;
pub use ozton_math as math;
pub use ozton_math::{
    control, control::Direction, position_xy, position_xyh, position_xyz, position_xyzh, qty,
    units, uom,
};
pub use ozton_motion as motion;
pub use ozton_runtime as runtime;
pub use ozton_runtime::{route, run, run_with_metadata};
pub use ozton_tracking::{self as tracking, shared_motors};
pub use ozton_ui as ui;

pub mod autonomous;
pub mod prelude;

/// Application provenance from the standard Ozton host build helper.
/// Environment expressions expand in the application, not the library.
#[macro_export]
macro_rules! build_metadata {
    () => {
        $crate::runtime::BuildMetadata {
            application: env!("CARGO_PKG_NAME"),
            version: env!("CARGO_PKG_VERSION"),
            source: $crate::runtime::SourceRevision {
                commit: env!("OZTON_APP_COMMIT"),
                tree: env!("OZTON_APP_TREE"),
            },
            ozton: $crate::runtime::SourceRevision {
                commit: env!("OZTON_COMMIT"),
                tree: env!("OZTON_TREE"),
            },
            compiler: env!("OZTON_APP_BUILD_COMPILER"),
            target: env!("OZTON_APP_BUILD_TARGET"),
            profile: env!("OZTON_APP_BUILD_PROFILE"),
            configuration: "route-selected",
        }
    };
}
