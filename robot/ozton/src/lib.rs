//! Ozton's programmed competition framework.

#![cfg_attr(docsrs, feature(doc_cfg))]

pub use ozton_diagnostics as diagnostics;
pub use ozton_drivetrain as drivetrain;
pub use ozton_game as field;
pub use ozton_game as game;
pub use ozton_game::{Alliance, FieldTransform, Perimeter, Setup, Side};
pub use ozton_localization as localization;
pub use ozton_macros::main;
pub use ozton_math as math;
pub use ozton_math::{
    control, control::Direction, position_xy, position_xyh, position_xyz, position_xyzh, qty,
    units, uom,
};
pub use ozton_motion as motion;
pub use ozton_runtime as runtime;
pub use ozton_runtime::{run, run_with_metadata};
pub use ozton_tracking::{self as tracking, Mounted, shared_motors};
pub use ozton_ui as ui;
pub use vexide;

pub mod autonomous;
pub mod calibration;
pub mod prelude;

/// Application provenance from the standard Ozton host build helper.
/// Environment expressions expand in the application, not the library.
#[doc(hidden)]
#[macro_export]
macro_rules! build_metadata {
    () => {
        $crate::runtime::BuildMetadata {
            application: env!("CARGO_PKG_NAME"),
            version: env!("CARGO_PKG_VERSION"),
            source: $crate::runtime::SourceRevision {
                commit: match option_env!("OZTON_APP_COMMIT") {
                    Some(value) => value,
                    None => "unknown",
                },
                tree: match option_env!("OZTON_APP_TREE") {
                    Some(value) => value,
                    None => "unknown",
                },
            },
            ozton: $crate::runtime::SourceRevision {
                commit: match option_env!("OZTON_COMMIT") {
                    Some(value) => value,
                    None => "unknown",
                },
                tree: match option_env!("OZTON_TREE") {
                    Some(value) => value,
                    None => "unknown",
                },
            },
            compiler: match option_env!("OZTON_APP_BUILD_COMPILER") {
                Some(value) => value,
                None => "unknown",
            },
            target: match option_env!("OZTON_APP_BUILD_TARGET") {
                Some(value) => value,
                None => "unknown",
            },
            profile: match option_env!("OZTON_APP_BUILD_PROFILE") {
                Some(value) => value,
                None => "unknown",
            },
            configuration: "route-selected",
        }
    };
}
