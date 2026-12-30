use std::time::{Duration, Instant};

use vex_v5_serial::{
    Connection, ConnectionType,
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
    serial::SerialError,
};

use super::{UploadEvent, UploadStage, V5Error, V5Result, check_cancel, fixed_name};
use crate::{CancellationToken, metadata::file_metadata};

fn write_size(link: ConnectionType, window: u16) -> V5Result<usize> {
    let cap = match link {
        ConnectionType::Wired => 4096,
        ConnectionType::Controller => 1024,
        ConnectionType::Bluetooth => 224,
    };
    // Zero means no advertised limit. Each write address must stay word aligned.
    let size = if window == 0 {
        cap
    } else {
        window.min(cap) & !3
    };
    if size == 0 {
        return Err(V5Error::InvalidMetadata(format!(
            "file window too small ({window})"
        )));
    }
    Ok(usize::from(size))
}

#[test]
fn write_windows_respect_alignment_and_transport() -> V5Result<()> {
    assert_eq!(write_size(ConnectionType::Controller, 0)?, 1024);
    assert_eq!(write_size(ConnectionType::Controller, 4096)?, 1024);
    assert_eq!(write_size(ConnectionType::Wired, 4095)?, 4092);
    assert_eq!(write_size(ConnectionType::Wired, 0)?, 4096);
    assert_eq!(write_size(ConnectionType::Bluetooth, 512)?, 224);
    assert!(write_size(ConnectionType::Wired, 2).is_err());
    Ok(())
}

pub(crate) async fn brain_file_metadata(
    conn: &mut impl Connection<Error = SerialError>,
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
pub(super) async fn upload_file_chunked(
    conn: &mut impl Connection<Error = SerialError>,
    stage: UploadStage,
    file_name: &str,
    ext: &str,
    data: &[u8],
    load_address: u32,
    linked_file: Option<&str>,
    after_upload: FileExitAction,
    cancel: Option<&CancellationToken>,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<usize> {
    check_cancel(cancel)?;
    let total_bytes = data.len();
    let total_u32 =
        u32::try_from(total_bytes).map_err(|_| V5Error::ProgramTooLarge(total_bytes))?;
    let link_type = conn.connection_type();
    let timeout = if link_type.is_controller() {
        Duration::from_secs(2)
    } else {
        Duration::from_millis(800)
    };
    let report = |operation: &str, bytes_sent: usize, error: &V5Error| UploadEvent {
        stage,
        file_name: file_name.to_owned(),
        bytes_sent,
        total_bytes,
        speed_bps: 0.,
        eta_secs: 0.,
        note: Some(format!(
            "{link_type:?} {stage:?} {file_name} {operation} at {bytes_sent}/{total_bytes} B failed ({error})"
        )),
    };
    let init = conn
        .handshake::<FileTransferInitializeReplyPacket>(
            timeout,
            2,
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
        .await
        .map_err(V5Error::from)
        .and_then(|reply| reply.payload.map_err(V5Error::from))
        .inspect_err(|error| on_event(report("initialize", 0, error)))?;

    if let Some(link) = linked_file {
        conn.handshake::<FileLinkReplyPacket>(
            timeout,
            2,
            FileLinkPacket::new(FileLinkPayload {
                vendor: FileVendor::User,
                reserved: 0,
                required_file: fixed_name(link)?,
            }),
        )
        .await
        .map_err(V5Error::from)
        .and_then(|reply| reply.payload.map_err(V5Error::from))
        .inspect_err(|error| on_event(report("link", 0, error)))?;
    }

    let chunk_size = write_size(link_type, init.window_size)?;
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
            conn.handshake::<FileDataWriteReplyPacket>(timeout, 2, packet)
                .await
                .map_err(V5Error::from)
                .and_then(|reply| reply.payload.map_err(V5Error::from))
                .inspect_err(|error| on_event(report("write", offset, error)))?;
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

    check_cancel(cancel)?;
    // An exit may already have committed the file and started the program.
    // A second exit then reports an uninitialized transfer, obscuring the lost reply.
    let exit = conn
        .handshake::<FileTransferExitReplyPacket>(
            Duration::from_secs(if link_type.is_controller() { 6 } else { 3 }),
            0,
            FileTransferExitPacket::new(after_upload),
        )
        .await
        .map_err(|error| {
            if matches!(after_upload, FileExitAction::RunProgram) {
                V5Error::StartUnconfirmed(error)
            } else {
                V5Error::from(error)
            }
        })
        .and_then(|reply| reply.payload.map_err(V5Error::from));
    exit.inspect_err(|error| on_event(report("finalize", offset, error)))?;

    Ok(total_bytes)
}
