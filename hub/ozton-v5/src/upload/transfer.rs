//! vexide/vex-v5-serial 0db59310e0ddfab38e131ac769b16bd3f50ff733
//! commands/file.rs::upload_file (MIT, see LICENSE-vex-v5-serial).
//! The published 0.5.2 packet API still uses separate payload types.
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

use super::{UploadEvent, UploadStage, V5Error, V5Result, fixed_name};
use crate::metadata::file_metadata;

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

const FILE_SAVE_TIMEOUT: Duration = Duration::from_secs(30);

#[allow(clippy::too_many_arguments)]
pub(super) async fn upload_file(
    connection: &mut impl Connection<Error = SerialError>,
    stage: UploadStage,
    file_name: &str,
    data: &[u8],
    load_address: u32,
    linked_file: Option<&str>,
    after_upload: FileExitAction,
    on_event: &mut impl FnMut(UploadEvent),
) -> V5Result<usize> {
    let extension = if stage == UploadStage::UploadingIni {
        "ini"
    } else {
        "bin"
    };
    let transfer_response = connection
        .handshake::<FileTransferInitializeReplyPacket>(
            Duration::from_millis(500),
            5,
            FileTransferInitializePacket::new(FileTransferInitializePayload {
                operation: FileTransferOperation::Write,
                target: FileTransferTarget::Qspi,
                vendor: FileVendor::User,
                options: FileInitOption::Overwrite,
                file_size: u32::try_from(data.len())
                    .map_err(|_| V5Error::ProgramTooLarge(data.len()))?,
                load_address,
                write_file_crc: VEX_CRC32.checksum(data),
                metadata: file_metadata(extension)?,
                file_name: fixed_name(file_name)?,
            }),
        )
        .await?
        .payload?;

    if let Some(linked_file) = linked_file {
        connection
            .handshake::<FileLinkReplyPacket>(
                Duration::from_millis(500),
                5,
                FileLinkPacket::new(FileLinkPayload {
                    vendor: FileVendor::User,
                    reserved: 0,
                    required_file: fixed_name(linked_file)?,
                }),
            )
            .await?
            .payload?;
    }

    // ConnectionType::max_chunk_size is private in the serial-only build.
    let max_chunk_size = match transfer_response.window_size {
        size @ 1..=4096 => usize::from(size),
        _ => 4096,
    };
    let mut offset = 0usize;
    let start = Instant::now();
    for chunk in data.chunks(max_chunk_size) {
        let mut chunk = chunk.to_vec();
        if chunk.len() < max_chunk_size && !chunk.len().is_multiple_of(4) {
            chunk.resize(chunk.len().next_multiple_of(4), 0);
        }
        let length = chunk.len();
        let packet = FileDataWritePacket::new(FileDataWritePayload {
            address: (load_address + offset as u32) as i32,
            chunk_data: chunk,
        });
        if connection.connection_type() == ConnectionType::Bluetooth {
            connection.send(packet).await?;
        } else {
            connection
                .handshake::<FileDataWriteReplyPacket>(Duration::from_millis(500), 5, packet)
                .await?
                .payload?;
        }
        offset += length;
        let bytes_sent = offset.min(data.len());
        let speed_bps = bytes_sent as f64 / start.elapsed().as_secs_f64().max(0.001);
        on_event(UploadEvent {
            stage,
            file_name: file_name.to_owned(),
            bytes_sent,
            total_bytes: data.len(),
            speed_bps,
            eta_secs: (data.len() - bytes_sent) as f64 / speed_bps,
            note: None,
        });
    }
    // VEXos ends the transfer on the first exit. Repeating it while flash
    // is still saving would report NackUninitializedTransfer on success.
    connection
        .handshake::<FileTransferExitReplyPacket>(
            FILE_SAVE_TIMEOUT,
            0,
            FileTransferExitPacket::new(after_upload),
        )
        .await?
        .payload?;
    Ok(data.len())
}
