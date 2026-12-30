mod cache;
mod patch;
#[cfg(test)]
mod tests;
mod transfer;

use std::{
    path::Path,
    time::{Duration, Instant},
};

use cache::{read_cached_base, save_cached_base};
pub use patch::build_patch;
use patch::{DIFF_MAX_SIZE, gzip_compress, validate_diff_size};
use tokio::time::sleep;
pub(crate) use transfer::brain_file_metadata;
use transfer::upload_file_chunked;
use vex_v5_serial::{
    Connection,
    commands::file::USER_PROGRAM_LOAD_ADDR,
    protocol::{VEX_CRC32, cdc2::file::FileExitAction},
    serial::{SerialConnection, SerialError},
};

use crate::{
    CancellationToken,
    connection::open_device,
    control::erase_user_file,
    error::{V5Error, V5Result},
    metadata::{AfterUpload, UploadStrategy, V5Metadata, fixed_name},
    radio::switch_to_download_channel_on,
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

/// Connects to USB/controller, switches to download channel if needed, and uploads `bin_path`.
pub async fn upload_program(
    preferred_port: Option<&str>,
    bin_path: &Path,
    opts: &UploadOptions,
    cancel: Option<CancellationToken>,
    mut on_event: impl FnMut(UploadEvent) + Send,
) -> V5Result<UploadSummary> {
    opts.metadata.validate()?;
    let started = Instant::now();
    let max_attempts = opts.retries.saturating_add(1);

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
            attempt > 0,
            started,
            cancel.as_ref(),
            &mut on_event,
        )
        .await;
        drop(conn);
        match res {
            Ok(summary) => return Ok(summary),
            Err(err) if matches!(err, V5Error::Cancelled) => return Err(err),
            Err(err) if err.is_retryable() && attempt + 1 < max_attempts => {
                // Recheck the Brain's base CRC on reconnect. A transport error alone
                // says nothing about whether an existing base needs replacement.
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
    retrying: bool,
    started: Instant,
    cancel: Option<&CancellationToken>,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<UploadSummary> {
    on_event(UploadEvent {
        stage: UploadStage::SwitchingRadio,
        file_name: format!("slot_{}.bin", opts.metadata.slot),
        bytes_sent: 0,
        total_bytes: 0,
        speed_bps: 0.0,
        eta_secs: 0.0,
        note: Some(format!(
            "Upload via {:?} on {port_name}",
            conn.connection_type()
        )),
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

            let remote = if opts.cold {
                None
            } else {
                brain_file_metadata(conn, fixed_name(&base_name)?).await?
            };
            let need_cold = match (&local_base, &remote) {
                (Some((_, cached_crc)), Some(meta)) => meta.crc32 != *cached_crc,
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
                // If the base committed but its reply or the header was lost,
                // only the linked executable needs another transfer.
                let resume = retrying
                    && remote.is_some_and(|meta| {
                        meta.linked_vendor.is_none()
                            && meta.load_address == USER_PROGRAM_LOAD_ADDR
                            && meta.size as usize == uploaded_base.len()
                            && meta.crc32 == VEX_CRC32.checksum(&uploaded_base)
                    });
                total_uploaded += replace_base(
                    conn,
                    &slot_bin,
                    &base_name,
                    (!resume).then_some(uploaded_base.as_slice()),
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

async fn replace_base(
    conn: &mut impl Connection<Error = SerialError>,
    slot_bin: &str,
    base_name: &str,
    uploaded_base: Option<&[u8]>,
    after: FileExitAction,
    cancel: Option<&CancellationToken>,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<usize> {
    // Vexide applies the linked patch without checking which base it was built for.
    // A disconnect after replacing the base must leave no old patch to launch.
    check_cancel(cancel)?;
    erase_user_file(conn, slot_bin).await?;
    if brain_file_metadata(conn, fixed_name(slot_bin)?)
        .await?
        .is_some()
    {
        return Err(V5Error::SlotStillPresent(slot_bin.to_owned()));
    }

    let base_bytes = if let Some(uploaded_base) = uploaded_base {
        on_event(UploadEvent {
            stage: UploadStage::UploadingBase,
            file_name: base_name.to_owned(),
            bytes_sent: 0,
            total_bytes: uploaded_base.len(),
            speed_bps: 0.0,
            eta_secs: 0.0,
            note: Some(format!(
                "Refreshing {base_name}. If interrupted, retry the upload before running this slot."
            )),
        });
        upload_file_chunked(
            conn,
            UploadStage::UploadingBase,
            base_name,
            "bin",
            uploaded_base,
            USER_PROGRAM_LOAD_ADDR,
            None,
            FileExitAction::DoNothing,
            cancel,
            on_event,
        )
        .await?
    } else {
        on_event(UploadEvent {
            stage: UploadStage::Finalizing,
            file_name: base_name.to_owned(),
            bytes_sent: 0,
            total_bytes: 0,
            speed_bps: 0.,
            eta_secs: 0.,
            note: Some(format!(
                "Verified {base_name} on reconnect. Retrying the linked header."
            )),
        });
        0
    };
    let header_bytes = upload_file_chunked(
        conn,
        UploadStage::Finalizing,
        slot_bin,
        "bin",
        &DUMMY_PATCH_HEADER.to_le_bytes(),
        DIFF_LOAD_ADDR,
        Some(base_name),
        after,
        cancel,
        on_event,
    )
    .await?;
    Ok(base_bytes + header_bytes)
}

fn check_cancel(cancel: Option<&CancellationToken>) -> V5Result<()> {
    if cancel.is_some_and(CancellationToken::is_cancelled) {
        Err(V5Error::Cancelled)
    } else {
        Ok(())
    }
}
