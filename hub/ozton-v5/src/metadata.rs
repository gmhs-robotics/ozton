use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use vex_v5_serial::{
    commands::file::J2000_EPOCH,
    protocol::{
        FixedString, Version,
        cdc2::file::{ExtensionType, FileExitAction, FileMetadata},
    },
};

use crate::error::{V5Error, V5Result};

/// VEXos program slot icon IDs matching VEXcode/vexide conventions.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u16)]
pub enum ProgramIcon {
    VexCodingStudio = 0,
    CoolX = 1,
    #[default]
    QuestionMark = 2,
    Pizza = 3,
    Clawbot = 10,
    Robot = 11,
    PowerButton = 12,
    Planets = 13,
    Alien = 27,
    AlienInUfo = 29,
    CupInField = 50,
    CupAndBall = 51,
    CodeFile = 920,
}

impl ProgramIcon {
    /// Parses a VEX/vexide icon slug from `Cargo.toml` metadata.
    pub fn from_slug(slug: &str) -> Self {
        match slug.trim().to_ascii_lowercase().as_str() {
            "vex-coding-studio" => Self::VexCodingStudio,
            "cool-x" => Self::CoolX,
            "pizza" => Self::Pizza,
            "clawbot" => Self::Clawbot,
            "robot" => Self::Robot,
            "power-button" => Self::PowerButton,
            "planets" => Self::Planets,
            "alien" => Self::Alien,
            "alien-in-ufo" => Self::AlienInUfo,
            "cup-in-field" => Self::CupInField,
            "cup-and-ball" => Self::CupAndBall,
            "code-file" => Self::CodeFile,
            _ => Self::QuestionMark,
        }
    }
}

/// Binary upload mode.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum UploadStrategy {
    #[default]
    Differential,
    Monolith,
}

/// Action requested from the V5 Brain when file transfer finishes.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AfterUpload {
    #[default]
    None,
    Run,
    ShowScreen,
}

impl From<AfterUpload> for FileExitAction {
    fn from(value: AfterUpload) -> Self {
        match value {
            AfterUpload::None => Self::DoNothing,
            AfterUpload::Run => Self::RunProgram,
            AfterUpload::ShowScreen => Self::ShowRunScreen,
        }
    }
}

/// Program metadata read from `[package.metadata.v5]` and passed to upload.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct V5Metadata {
    pub slot: u8,
    pub name: String,
    pub description: String,
    pub icon: ProgramIcon,
    pub program_type: String,
    pub compress: bool,
    pub upload_strategy: UploadStrategy,
}

impl Default for V5Metadata {
    fn default() -> Self {
        Self {
            slot: 1,
            name: "ozton".to_owned(),
            description: "Built with ozton".to_owned(),
            icon: ProgramIcon::Robot,
            program_type: "vexide".to_owned(),
            compress: true,
            upload_strategy: UploadStrategy::Differential,
        }
    }
}

impl V5Metadata {
    /// Validates that slot is in 1..=8.
    pub fn validate(&self) -> V5Result<()> {
        if !(1..=8).contains(&self.slot) {
            return Err(V5Error::InvalidSlot(self.slot));
        }
        Ok(())
    }

    /// Formats the `slot_N.ini` program catalog file expected by VEXos.
    pub fn format_ini(&self) -> V5Result<String> {
        self.validate()?;
        Ok(format!(
            "[project]\nide={}\n[program]\nname={}\nslot={}\nicon=USER{:03}x.bmp\niconalt=\ndescription={}",
            self.program_type,
            self.name,
            self.slot - 1,
            self.icon as u16,
            self.description,
        ))
    }
}

pub(crate) fn fixed_name(name: impl Into<String>) -> V5Result<FixedString<23>> {
    let s = name.into();
    FixedString::new(s.clone()).map_err(|err| V5Error::InvalidMetadata(format!("{s}: {err}")))
}

pub(crate) fn file_metadata(ext: &str) -> V5Result<FileMetadata> {
    let extension =
        FixedString::new(ext).map_err(|err| V5Error::InvalidMetadata(format!("{ext}: {err}")))?;
    let unix_secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(J2000_EPOCH, |d| d.as_secs());
    let timestamp = i32::try_from(unix_secs.saturating_sub(J2000_EPOCH)).unwrap_or(0);
    Ok(FileMetadata {
        extension,
        extension_type: ExtensionType::default(),
        timestamp,
        version: Version {
            major: 1,
            minor: 0,
            build: 0,
            beta: 0,
        },
    })
}
