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

const MAX_WRITE_CHUNK: u16 = 4096;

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
