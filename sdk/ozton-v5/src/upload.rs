use std::{
    io::Write,
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use flate2::{Compression, GzBuilder};
use tokio::time::sleep;
use vex_v5_serial::{
    Connection, ConnectionType,
    commands::file::USER_PROGRAM_LOAD_ADDR,
    protocol::{
        FixedString, VEX_CRC32,
        cdc2::{
            Cdc2Ack,
            file::{
                FileDataWritePacket, FileDataWritePayload, FileDataWriteReplyPacket,
                FileExitAction, FileInitOption, FileLinkPacket, FileLinkPayload,
                FileLinkReplyPacket, FileMetadataPacket, FileMetadataPayload,
                FileMetadataReplyPacket, FileMetadataReplyPayload, FileTransferExitPacket,
                FileTransferExitReplyPacket, FileTransferInitializePacket,
                FileTransferInitializePayload, FileTransferInitializeReplyPacket,
                FileTransferOperation, FileTransferTarget, FileVendor,
            },
        },
    },
    serial::SerialConnection,
};

use crate::{
    connection::open_device,
    error::{V5Error, V5Result},
    metadata::{AfterUpload, UploadStrategy, V5Metadata, file_metadata, fixed_name},
    radio::switch_to_download_channel_on,
};

const DIFF_LOAD_ADDR: u32 = 0x07A0_0000;
const DIFF_MAX_SIZE: usize = 0x0020_0000;
const DUMMY_PATCH_HEADER: u32 = 0x0000_B2DF;
const MAX_WRITE_CHUNK: u16 = 4096;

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

/// Options controlling upload strategy, post-upload execution, and transient retries.
#[derive(Debug, Clone)]
pub struct UploadOptions {
    pub metadata: V5Metadata,
    pub after: AfterUpload,
    pub cold: bool,
    pub retries: usize,
}

impl UploadOptions {
    pub fn new(metadata: V5Metadata) -> Self {
        Self {
            metadata,
            after: AfterUpload::Run,
            cold: false,
            retries: 2,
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

/// Connects to USB/controller, switches to download channel if needed, and uploads `bin_path`.
pub async fn upload_program(
    preferred_port: Option<&str>,
    bin_path: &Path,
    opts: &UploadOptions,
    cancel: Option<Arc<AtomicBool>>,
    mut on_event: impl FnMut(UploadEvent) + Send,
) -> V5Result<UploadSummary> {
    opts.metadata.validate()?;
    let started = Instant::now();
    let max_attempts = opts.retries.saturating_add(1);
    let mut force_cold = opts.cold;

    for attempt in 0..max_attempts {
        check_cancel(cancel.as_ref())?;
        on_event(UploadEvent {
            stage: UploadStage::Connecting,
            file_name: format!("slot_{}.bin", opts.metadata.slot),
            bytes_sent: 0,
            total_bytes: 0,
            speed_bps: 0.0,
            eta_secs: 0.0,
            note: (attempt > 0).then(|| {
                format!(
                    "Retrying upload (attempt {}/{max_attempts})...",
                    attempt + 1
                )
            }),
        });

        let (mut conn, info) = open_device(preferred_port)?;
        let res = upload_once(
            &mut conn,
            &info.system_port,
            bin_path,
            opts,
            force_cold,
            started,
            cancel.as_ref(),
            &mut on_event,
        )
        .await;
        match res {
            Ok(summary) => return Ok(summary),
            Err(err) if matches!(err, V5Error::Cancelled) => return Err(err),
            Err(err) if err.is_retryable() && attempt + 1 < max_attempts => {
                // Retry the small differential patch on transient link hiccups first;
                // only fall back to a full cold upload on a NACK or on the final attempt.
                let is_last_retry = attempt + 2 >= max_attempts;
                if matches!(opts.metadata.upload_strategy, UploadStrategy::Differential)
                    && (matches!(err, V5Error::Nack(_)) || is_last_retry)
                {
                    force_cold = true;
                }
                on_event(UploadEvent {
                    stage: UploadStage::Connecting,
                    file_name: format!("slot_{}.bin", opts.metadata.slot),
                    bytes_sent: 0,
                    total_bytes: 0,
                    speed_bps: 0.0,
                    eta_secs: 0.0,
                    note: Some(format!("Transient error ({err}); reconnecting...")),
                });
                sleep(Duration::from_millis(450)).await;
            }
            Err(err) => return Err(err),
        }
    }

    Err(V5Error::NoDeviceFound)
}

#[allow(clippy::too_many_arguments)]
async fn upload_once(
    conn: &mut SerialConnection,
    port_name: &str,
    bin_path: &Path,
    opts: &UploadOptions,
    force_cold: bool,
    started: Instant,
    cancel: Option<&Arc<AtomicBool>>,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<UploadSummary> {
    on_event(UploadEvent {
        stage: UploadStage::SwitchingRadio,
        file_name: format!("slot_{}.bin", opts.metadata.slot),
        bytes_sent: 0,
        total_bytes: 0,
        speed_bps: 0.0,
        eta_secs: 0.0,
        note: None,
    });
    switch_to_download_channel_on(conn, Some(port_name), cancel).await?;

    let slot = opts.metadata.slot;
    let slot_bin = format!("slot_{slot}.bin");
    let slot_ini = format!("slot_{slot}.ini");
    let mut total_uploaded = 0usize;

    let ini = opts.metadata.format_ini()?;
    let needs_ini = match brain_file_metadata(conn, fixed_name(&slot_ini)?).await? {
        Some(meta) => meta.crc32 != VEX_CRC32.checksum(ini.as_bytes()),
        None => true,
    };
    if needs_ini {
        total_uploaded += upload_file_chunked(
            conn,
            UploadStage::UploadingIni,
            &slot_ini,
            "ini",
            ini.as_bytes(),
            USER_PROGRAM_LOAD_ADDR,
            None,
            FileExitAction::DoNothing,
            cancel,
            on_event,
        )
        .await?;
    }

    let raw_bin = tokio::fs::read(bin_path).await?;
    let mut used_patch = false;
    match opts.metadata.upload_strategy {
        UploadStrategy::Monolith => {
            let mut payload = raw_bin;
            if opts.metadata.compress {
                payload = gzip_compress(&payload)?;
            }
            total_uploaded += upload_file_chunked(
                conn,
                UploadStage::UploadingMonolith,
                &slot_bin,
                "bin",
                &payload,
                USER_PROGRAM_LOAD_ADDR,
                None,
                opts.after.into(),
                cancel,
                on_event,
            )
            .await?;
        }
        UploadStrategy::Differential => {
            let base_name = format!("slot_{slot}.base.bin");
            let base_path = bin_path.with_file_name(&base_name);
            let local_base = read_cached_base(&base_path).await;

            on_event(UploadEvent {
                stage: UploadStage::CheckingMetadata,
                file_name: base_name.clone(),
                bytes_sent: 0,
                total_bytes: 0,
                speed_bps: 0.0,
                eta_secs: 0.0,
                note: None,
            });

            let need_cold = force_cold
                || match (
                    &local_base,
                    brain_file_metadata(conn, fixed_name(&base_name)?).await?,
                ) {
                    (Some((_, cached_crc)), Some(brain_meta)) => brain_meta.crc32 != *cached_crc,
                    _ => true,
                };

            let mut cached_cold: Option<Vec<u8>> = None;
            if !need_cold && let Some((base_raw, _)) = local_base {
                validate_diff_size(base_raw.len(), raw_bin.len())?;
                on_event(UploadEvent {
                    stage: UploadStage::BuildingPatch,
                    file_name: slot_bin.clone(),
                    bytes_sent: 0,
                    total_bytes: raw_bin.len(),
                    speed_bps: 0.0,
                    eta_secs: 0.0,
                    note: None,
                });
                let patch_raw = build_patch(&base_raw, &raw_bin)?;
                if patch_raw.len() <= DIFF_MAX_SIZE {
                    let patch_gz = gzip_compress(&patch_raw)?;
                    let cold_payload = if opts.metadata.compress {
                        gzip_compress(&raw_bin)?
                    } else {
                        raw_bin.clone()
                    };
                    if patch_gz.len() < cold_payload.len() {
                        total_uploaded += upload_file_chunked(
                            conn,
                            UploadStage::UploadingPatch,
                            &slot_bin,
                            "bin",
                            &patch_gz,
                            DIFF_LOAD_ADDR,
                            Some(&base_name),
                            opts.after.into(),
                            cancel,
                            on_event,
                        )
                        .await?;
                        used_patch = true;
                    } else {
                        cached_cold = Some(cold_payload);
                    }
                }
            }

            if !used_patch {
                validate_diff_size(raw_bin.len(), raw_bin.len())?;
                let uploaded_base = match cached_cold {
                    Some(bytes) => bytes,
                    None if opts.metadata.compress => gzip_compress(&raw_bin)?,
                    None => raw_bin.clone(),
                };
                total_uploaded += upload_file_chunked(
                    conn,
                    UploadStage::UploadingBase,
                    &base_name,
                    "bin",
                    &uploaded_base,
                    USER_PROGRAM_LOAD_ADDR,
                    None,
                    FileExitAction::DoNothing,
                    cancel,
                    on_event,
                )
                .await?;
                total_uploaded += upload_file_chunked(
                    conn,
                    UploadStage::Finalizing,
                    &slot_bin,
                    "bin",
                    &DUMMY_PATCH_HEADER.to_le_bytes(),
                    DIFF_LOAD_ADDR,
                    Some(&base_name),
                    opts.after.into(),
                    cancel,
                    on_event,
                )
                .await?;
                save_cached_base(&base_path, &raw_bin, VEX_CRC32.checksum(&uploaded_base)).await?;
            }
        }
    }

    Ok(UploadSummary {
        slot,
        port: port_name.to_owned(),
        used_patch,
        bytes_uploaded: total_uploaded,
        elapsed: started.elapsed(),
    })
}

async fn brain_file_metadata(
    conn: &mut SerialConnection,
    file_name: FixedString<23>,
) -> V5Result<Option<FileMetadataReplyPayload>> {
    let reply = conn
        .handshake::<FileMetadataReplyPacket>(
            Duration::from_secs(1),
            2,
            FileMetadataPacket::new(FileMetadataPayload {
                vendor: FileVendor::User,
                reserved: 0,
                file_name,
            }),
        )
        .await?;
    match reply.payload {
        Ok(meta) => Ok(meta),
        Err(Cdc2Ack::NackProgramFile) => Ok(None),
        Err(err) => Err(V5Error::Nack(err)),
    }
}

#[allow(clippy::too_many_arguments)]
async fn upload_file_chunked(
    conn: &mut SerialConnection,
    stage: UploadStage,
    file_name: &str,
    ext: &str,
    data: &[u8],
    load_address: u32,
    linked_file: Option<&str>,
    after_upload: FileExitAction,
    cancel: Option<&Arc<AtomicBool>>,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<usize> {
    check_cancel(cancel)?;
    let total_bytes = data.len();
    let total_u32 =
        u32::try_from(total_bytes).map_err(|_| V5Error::ProgramTooLarge(total_bytes))?;
    let init = conn
        .handshake::<FileTransferInitializeReplyPacket>(
            Duration::from_millis(800),
            5,
            FileTransferInitializePacket::new(FileTransferInitializePayload {
                operation: FileTransferOperation::Write,
                target: FileTransferTarget::Qspi,
                vendor: FileVendor::User,
                options: FileInitOption::Overwrite,
                file_size: total_u32,
                write_file_crc: VEX_CRC32.checksum(data),
                load_address,
                metadata: file_metadata(ext)?,
                file_name: fixed_name(file_name)?,
            }),
        )
        .await?
        .payload?;

    if let Some(link) = linked_file {
        conn.handshake::<FileLinkReplyPacket>(
            Duration::from_millis(800),
            5,
            FileLinkPacket::new(FileLinkPayload {
                vendor: FileVendor::User,
                reserved: 0,
                required_file: fixed_name(link)?,
            }),
        )
        .await?
        .payload?;
    }

    let chunk_size = usize::from(match conn.connection_type() {
        ConnectionType::Bluetooth => 224u16,
        _ => init.window_size.clamp(1, MAX_WRITE_CHUNK),
    });

    let xfer_start = Instant::now();
    let mut offset = 0usize;
    for chunk in data.chunks(chunk_size) {
        check_cancel(cancel)?;
        let mut padded = chunk.to_vec();
        if padded.len() < chunk_size && padded.len() % 4 != 0 {
            padded.resize(padded.len() + (4 - padded.len() % 4), 0);
        }

        let offset_u32 = u32::try_from(offset).map_err(|_| V5Error::ProgramTooLarge(offset))?;
        let packet = FileDataWritePacket::new(FileDataWritePayload {
            address: load_address.saturating_add(offset_u32) as i32,
            chunk_data: padded,
        });

        if conn.connection_type() == ConnectionType::Bluetooth {
            conn.send(packet).await?;
        } else {
            conn.handshake::<FileDataWriteReplyPacket>(Duration::from_millis(750), 5, packet)
                .await?
                .payload?;
        }

        offset = offset.saturating_add(chunk.len());
        let elapsed = xfer_start.elapsed().as_secs_f64().max(0.001);
        let speed_bps = (offset as f64) / elapsed;
        let remaining = total_bytes.saturating_sub(offset) as f64;
        let eta_secs = if speed_bps > 1.0 {
            remaining / speed_bps
        } else {
            0.0
        };
        on_event(UploadEvent {
            stage,
            file_name: file_name.to_owned(),
            bytes_sent: offset,
            total_bytes,
            speed_bps,
            eta_secs,
            note: None,
        });
    }

    conn.handshake::<FileTransferExitReplyPacket>(
        Duration::from_millis(1200),
        5,
        FileTransferExitPacket::new(after_upload),
    )
    .await?
    .payload?;

    Ok(total_bytes)
}

async fn read_cached_base(path: &Path) -> Option<(Vec<u8>, u32)> {
    let mut bytes = tokio::fs::read(path).await.ok()?;
    if bytes.len() < 4 {
        return None;
    }
    let crc_bytes: [u8; 4] = bytes.split_off(bytes.len() - 4).try_into().ok()?;
    Some((bytes, u32::from_le_bytes(crc_bytes)))
}

async fn save_cached_base(path: &Path, raw: &[u8], uploaded_crc: u32) -> V5Result<()> {
    let mut out = Vec::with_capacity(raw.len() + 4);
    out.extend_from_slice(raw);
    out.extend_from_slice(&uploaded_crc.to_le_bytes());
    tokio::fs::write(path, out).await?;
    Ok(())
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

fn check_cancel(cancel: Option<&Arc<AtomicBool>>) -> V5Result<()> {
    if cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
        Err(V5Error::Cancelled)
    } else {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_patch_writes_offset_8_metadata_header() -> Result<(), V5Error> {
        let old = vec![1u8; 256];
        let mut new = old.clone();
        new[100] = 99;
        let patch = build_patch(&old, &new)?;
        let len_bytes: [u8; 4] = patch[8..12]
            .try_into()
            .map_err(|_| V5Error::PatchTooLarge(0))?;
        let old_bytes: [u8; 4] = patch[12..16]
            .try_into()
            .map_err(|_| V5Error::PatchTooLarge(0))?;
        let new_bytes: [u8; 4] = patch[16..20]
            .try_into()
            .map_err(|_| V5Error::PatchTooLarge(0))?;
        assert_eq!(
            usize::try_from(u32::from_le_bytes(len_bytes)).unwrap_or(0),
            patch.len()
        );
        assert_eq!(u32::from_le_bytes(old_bytes), 256);
        assert_eq!(u32::from_le_bytes(new_bytes), 256);
        Ok(())
    }

    #[test]
    fn cancel_flag_aborts_immediately() {
        let flag = Arc::new(AtomicBool::new(true));
        assert!(matches!(check_cancel(Some(&flag)), Err(V5Error::Cancelled)));
    }
}
