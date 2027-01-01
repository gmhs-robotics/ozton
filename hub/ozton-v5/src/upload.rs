//! Port of vexide/cargo-v5 4bb0771413a617b1e1e9799df1d556fbd03e6f17
//! src/commands/upload.rs (MIT, see LICENSE-cargo-v5).
//! Hub supplies the staged binary, cancellation and progress sink.
#[cfg(test)]
mod tests;
mod transfer;

use std::{
    io::Write,
    path::Path,
    time::{Duration, Instant},
};

use flate2::{Compression, GzBuilder};
use tokio::io::AsyncWriteExt;
pub(crate) use transfer::brain_file_metadata;
use transfer::upload_file;
use vex_v5_serial::{
    Connection,
    commands::file::USER_PROGRAM_LOAD_ADDR,
    protocol::{VEX_CRC32, cdc2::file::FileExitAction},
    serial::SerialError,
};

use crate::{
    CancellationToken,
    connection::open_device,
    error::{V5Error, V5Result},
    metadata::{AfterUpload, UploadStrategy, V5Metadata, fixed_name},
    radio::switch_to_download_channel,
};

const DIFF_LOAD_ADDR: u32 = 0x07A0_0000;
const DUMMY_PATCH_HEADER: u32 = 0x0000_B2DF;

/// Coarse stage indicator reported alongside byte progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UploadStage {
    Connecting,
    SwitchingRadio,
    CheckingMetadata,
    UploadingIni,
    UploadingBase,
    BuildingPatch,
    UploadingPatch,
    UploadingMonolith,
    Finalizing,
}

/// Real-time upload progress snapshot for IDE bars and telemetry.
#[derive(Debug, Clone)]
pub struct UploadEvent {
    pub stage: UploadStage,
    pub file_name: String,
    pub bytes_sent: usize,
    pub total_bytes: usize,
    pub speed_bps: f64,
    pub eta_secs: f64,
    pub note: Option<String>,
}

/// Options controlling upload strategy, post-upload execution, and cache refresh.
#[derive(Debug, Clone)]
pub struct UploadOptions {
    pub metadata: V5Metadata,
    pub after: AfterUpload,
    pub cold: bool,
}

impl UploadOptions {
    pub fn new(metadata: V5Metadata) -> Self {
        Self {
            metadata,
            after: AfterUpload::None,
            cold: false,
        }
    }
}

/// Summary returned upon successful upload.
#[derive(Debug, Clone)]
pub struct UploadSummary {
    pub slot: u8,
    pub port: String,
    pub used_patch: bool,
    pub bytes_uploaded: usize,
    pub elapsed: Duration,
}

impl UploadEvent {
    fn new(stage: UploadStage, file_name: &str) -> Self {
        Self {
            stage,
            file_name: file_name.to_owned(),
            bytes_sent: 0,
            total_bytes: 0,
            speed_bps: 0.,
            eta_secs: 0.,
            note: None,
        }
    }
}

pub async fn upload_program(
    preferred_port: Option<&str>,
    path: &Path,
    opts: &UploadOptions,
    cancel: Option<CancellationToken>,
    mut on_event: impl FnMut(UploadEvent) + Send,
) -> V5Result<UploadSummary> {
    opts.metadata.validate()?;
    let started = Instant::now();
    let slot = opts.metadata.slot;
    let name = format!("slot_{slot}.bin");
    let cancel = cancel.unwrap_or_default();
    let upload = async {
        on_event(UploadEvent::new(UploadStage::Connecting, &name));
        let (mut connection, device) = open_device(preferred_port)?;
        let port = device.system_port;
        on_event(UploadEvent {
            note: Some(format!(
                "Upload via {:?} on {port}",
                connection.connection_type()
            )),
            ..UploadEvent::new(UploadStage::SwitchingRadio, &name)
        });
        switch_to_download_channel(&mut connection, None).await?;
        let (bytes_uploaded, used_patch) =
            upload_to(&mut connection, path, opts, &mut on_event).await?;
        Ok(UploadSummary {
            slot,
            port,
            used_patch,
            bytes_uploaded,
            elapsed: started.elapsed(),
        })
    };
    tokio::select! {
        biased;
        () = cancel.cancelled() => Err(V5Error::Cancelled),
        result = upload => result,
    }
}

async fn upload_to(
    connection: &mut impl Connection<Error = SerialError>,
    path: &Path,
    opts: &UploadOptions,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<(usize, bool)> {
    let slot = opts.metadata.slot;
    let slot_file_name = format!("slot_{slot}.bin");
    let ini_file_name = format!("slot_{slot}.ini");
    let ini = opts.metadata.format_ini()?;
    let mut bytes = 0;
    on_event(UploadEvent::new(
        UploadStage::CheckingMetadata,
        &ini_file_name,
    ));
    let needs_ini_upload = brain_file_metadata(connection, fixed_name(&ini_file_name)?)
        .await?
        .is_none_or(|meta| meta.crc32 != VEX_CRC32.checksum(ini.as_bytes()));
    if needs_ini_upload {
        bytes += upload_file(
            connection,
            UploadStage::UploadingIni,
            &ini_file_name,
            ini.as_bytes(),
            USER_PROGRAM_LOAD_ADDR,
            None,
            FileExitAction::DoNothing,
            on_event,
        )
        .await?;
    }
    let compress = opts.metadata.compress;
    let after = opts.after.into();
    match opts.metadata.upload_strategy {
        UploadStrategy::Monolith => {
            let mut data = tokio::fs::read(path).await?;
            if compress {
                data = gzip_compress(&data)?;
            }
            bytes += upload_file(
                connection,
                UploadStage::UploadingMonolith,
                &slot_file_name,
                &data,
                USER_PROGRAM_LOAD_ADDR,
                None,
                after,
                on_event,
            )
            .await?;
        }
        UploadStrategy::Differential => {
            let base_file_name = format!("slot_{slot}.base.bin");
            let base_path = path.with_file_name(&base_file_name);
            let base = if opts.cold {
                None
            } else {
                match tokio::fs::read(&base_path).await {
                    Ok(contents) => Some(contents),
                    Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
                    Err(error) => return Err(error.into()),
                }
            };

            // cargo-v5 stores the uncompressed base followed by the CRC of the
            // bytes actually sent to flash, which can be gzip-compressed.
            if let Some(contents) = &base
                && let Some((base, crc)) = contents.split_last_chunk::<4>()
                && let Some(meta) =
                    brain_file_metadata(connection, fixed_name(&base_file_name)?).await?
                && meta.crc32 == u32::from_le_bytes(*crc)
            {
                on_event(UploadEvent::new(
                    UploadStage::BuildingPatch,
                    &slot_file_name,
                ));
                let new = tokio::fs::read(path).await?;
                validate_diff_size(base.len(), new.len())?;
                let patch = build_patch(base, &new)?;
                if patch.len() > DIFF_MAX_SIZE {
                    return Err(V5Error::PatchTooLarge(patch.len()));
                }
                let patch = gzip_compress(&patch)?;
                bytes += upload_file(
                    connection,
                    UploadStage::UploadingPatch,
                    &slot_file_name,
                    &patch,
                    DIFF_LOAD_ADDR,
                    Some(&base_file_name),
                    after,
                    on_event,
                )
                .await?;
                return Ok((bytes, true));
            }

            let mut base_data = tokio::fs::read(path).await?;
            if base_data.len() > DIFF_MAX_SIZE {
                return Err(V5Error::ProgramTooLarge(base_data.len()));
            }
            let mut base_file = tokio::fs::File::create(&base_path).await?;
            base_file.write_all(&base_data).await?;
            if compress {
                base_data = gzip_compress(&base_data)?;
            }
            base_file
                .write_all(&VEX_CRC32.checksum(&base_data).to_le_bytes())
                .await?;
            base_file.flush().await?;

            bytes += upload_file(
                connection,
                UploadStage::UploadingBase,
                &base_file_name,
                &base_data,
                USER_PROGRAM_LOAD_ADDR,
                None,
                FileExitAction::DoNothing,
                on_event,
            )
            .await?;
            // Overwrite any previous patch with an invalid header so vexide
            // skips patching and uses the linked base unchanged.
            bytes += upload_file(
                connection,
                UploadStage::Finalizing,
                &slot_file_name,
                &DUMMY_PATCH_HEADER.to_le_bytes(),
                DIFF_LOAD_ADDR,
                Some(&base_file_name),
                after,
                on_event,
            )
            .await?;
        }
    }
    Ok((bytes, false))
}

const DIFF_MAX_SIZE: usize = 0x0020_0000;

/// Builds a vexide differential patch with the 12-byte offset-8 header splice.
pub fn build_patch(old: &[u8], new: &[u8]) -> V5Result<Vec<u8>> {
    let mut patch = Vec::new();
    bidiff::simple_diff(old, new, &mut patch)?;
    let total_len = u32::try_from(patch.len().saturating_add(12))
        .map_err(|_| V5Error::PatchTooLarge(patch.len()))?;
    let old_len = u32::try_from(old.len()).map_err(|_| V5Error::ProgramTooLarge(old.len()))?;
    let new_len = u32::try_from(new.len()).map_err(|_| V5Error::ProgramTooLarge(new.len()))?;
    patch.reserve(12);
    patch.splice(8..8, total_len.to_le_bytes());
    patch.splice(12..12, old_len.to_le_bytes());
    patch.splice(16..16, new_len.to_le_bytes());
    Ok(patch)
}

fn gzip_compress(data: &[u8]) -> V5Result<Vec<u8>> {
    let mut encoder = GzBuilder::new().write(Vec::new(), Compression::best());
    encoder.write_all(data)?;
    Ok(encoder.finish()?)
}

fn validate_diff_size(base_len: usize, new_len: usize) -> V5Result<()> {
    if base_len > DIFF_MAX_SIZE {
        return Err(V5Error::ProgramTooLarge(base_len));
    }
    if new_len > DIFF_MAX_SIZE {
        return Err(V5Error::ProgramTooLarge(new_len));
    }
    Ok(())
}
