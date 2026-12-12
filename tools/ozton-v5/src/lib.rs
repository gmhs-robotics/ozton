//! Native VEX V5 build, ELF-to-BIN objcopy, wireless radio switching, and CDC2 upload/run crate.

pub mod build;
pub mod connection;
pub mod control;
pub mod error;
pub mod metadata;
pub mod radio;
pub mod upload;

pub use build::{BuildEvent, BuildOptions, BuildOutput, V5_TARGET_TRIPLE, build_project, objcopy};
pub use connection::{DeviceKind, V5DeviceInfo, list_devices, open_device};
pub use control::{run_slot, run_slot_over_usb, stop_slot, stop_slot_over_usb};
pub use error::{V5Error, V5Result};
pub use metadata::{AfterUpload, ProgramIcon, UploadStrategy, V5Metadata};
pub use radio::{is_connection_wireless, switch_to_download_channel};
pub use upload::{
    UploadEvent, UploadOptions, UploadStage, UploadSummary, build_patch, upload_program,
};
