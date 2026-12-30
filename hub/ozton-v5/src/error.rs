use std::io;

use thiserror::Error;
use vex_v5_serial::{protocol::cdc2::Cdc2Ack, serial::SerialError};

/// Errors returned by native V5 build, connection, and CDC2 transfer operations.
#[derive(Debug, Error)]
pub enum V5Error {
    #[error("no VEX V5 Brain or Controller found on USB")]
    NoDeviceFound,

    #[error("serial port `{0}` was not found")]
    PortNotFound(String),

    #[error("unknown VEX serial device (no controller or user port found)")]
    UnsupportedDevice,

    #[error("serial communication error: {0}")]
    Serial(#[from] SerialError),

    #[error("VEXos rejected command ({0:?})")]
    Nack(#[from] Cdc2Ack),

    #[error("start acknowledgment missing ({0}). Check the Brain before retrying")]
    StartUnconfirmed(SerialError),

    #[error("controller radio stuck in re-pairing channel (9); power-cycle controller and brain")]
    RadioChannelStuck,

    #[error("timed out waiting for radio to enter download channel switch")]
    RadioChannelDisconnectTimeout,

    #[error("timed out waiting for controller radio to reconnect on download channel")]
    RadioChannelReconnectTimeout,

    #[error("upload slot must be in 1..=8 (got {0})")]
    InvalidSlot(u8),

    #[error("Brain still reports {0} after erase. The differential base was left unchanged.")]
    SlotStillPresent(String),

    #[error("program binary is too large for differential upload ({0} bytes > 2 MiB)")]
    ProgramTooLarge(usize),

    #[error("differential patch is too large ({0} bytes > 2 MiB)")]
    PatchTooLarge(usize),

    #[error("cargo build failed (exit code {code:?})")]
    BuildFailed {
        code: Option<i32>,
        diagnostics: String,
    },

    #[error("{0}")]
    FirmwareSelection(String),

    #[error("no ELF executable produced by cargo build")]
    NoElfArtifact,

    #[error("ELF parse error: {0}")]
    ElfParse(#[from] object::Error),

    #[error("invalid metadata string for VEX packet: {0}")]
    InvalidMetadata(String),

    #[error("operation cancelled")]
    Cancelled,

    #[error("I/O error: {0}")]
    Io(#[from] io::Error),
}

impl V5Error {
    /// Returns true if retrying or reconnecting has a realistic chance of succeeding.
    pub fn is_retryable(&self) -> bool {
        match self {
            Self::Serial(
                SerialError::Timeout | SerialError::IoError(_) | SerialError::DecodeError(_),
            )
            | Self::RadioChannelDisconnectTimeout
            | Self::RadioChannelReconnectTimeout => true,
            Self::Serial(SerialError::Nack(ack)) | Self::Nack(ack) => {
                !matches!(ack, Cdc2Ack::NackProgramFile)
            }
            _ => false,
        }
    }
}

pub type V5Result<T> = Result<T, V5Error>;
