use std::time::{Duration, Instant};

use tokio::time::sleep;
use vex_v5_serial::{
    Connection,
    protocol::{
        cdc::{ProductType, SystemVersionPacket, SystemVersionReplyPacket},
        cdc2::{
            file::{FileControlGroup, FileControlPacket, FileControlReplyPacket, RadioChannel},
            system::{
                RadioStatusPacket, RadioStatusReplyPacket, SystemFlagsPacket,
                SystemFlagsReplyPacket,
            },
        },
    },
    serial::SerialConnection,
};

use crate::{
    CancellationToken,
    connection::open_device,
    error::{V5Error, V5Result},
};

const RADIO_CHANNEL_DOWNLOAD: u8 = 5;
const RADIO_CHANNEL_STUCK: u8 = 9;
const RADIO_CHANNEL_BLUETOOTH: u8 = 245;
const RADIO_POLL_INTERVAL: Duration = Duration::from_millis(75);

/// Returns `true` when connected wirelessly through a V5 Controller radio link.
pub async fn is_connection_wireless(connection: &mut SerialConnection) -> V5Result<bool> {
    let version = connection
        .handshake::<SystemVersionReplyPacket>(
            Duration::from_millis(500),
            1,
            SystemVersionPacket::new(()),
        )
        .await?;
    let flags = connection
        .handshake::<SystemFlagsReplyPacket>(
            Duration::from_millis(500),
            1,
            SystemFlagsPacket::new(()),
        )
        .await?
        .payload?;
    let tethered = flags.flags & (1 << 8) != 0;
    Ok(!tethered && version.payload.product_type == ProductType::Controller)
}

/// Switches a wireless controller connection from Pit to Download channel before uploads.
pub async fn switch_to_download_channel(
    connection: &mut SerialConnection,
    cancel: Option<&CancellationToken>,
) -> V5Result<()> {
    switch_to_download_channel_on(connection, None, cancel).await
}

/// Like [`switch_to_download_channel`], but reopens `preferred_port` if the USB handle drops during switch.
pub(crate) async fn switch_to_download_channel_on(
    connection: &mut SerialConnection,
    preferred_port: Option<&str>,
    cancel: Option<&CancellationToken>,
) -> V5Result<()> {
    let repairing_deadline = Instant::now() + Duration::from_secs(3);
    let status = loop {
        let status = match connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_secs(2),
                3,
                RadioStatusPacket::new(()),
            )
            .await
        {
            Ok(reply) => match reply.payload {
                Ok(status) => status,
                Err(nack) => {
                    if !is_connection_wireless(connection).await? {
                        return Ok(());
                    }
                    return Err(V5Error::Nack(nack));
                }
            },
            Err(err) => {
                if !is_connection_wireless(connection).await? {
                    return Ok(());
                }
                return Err(err.into());
            }
        };

        if status.channel != RADIO_CHANNEL_STUCK {
            break status;
        }
        // A reconnect can catch the controller still re-pairing after a transfer.
        if cancel.is_some_and(CancellationToken::is_cancelled) {
            return Err(V5Error::Cancelled);
        }
        if Instant::now() >= repairing_deadline {
            return Err(V5Error::RadioChannelStuck);
        }
        sleep(Duration::from_millis(250)).await;
    };
    match status.channel {
        RADIO_CHANNEL_DOWNLOAD | RADIO_CHANNEL_BLUETOOTH => return Ok(()),
        _ => {}
    }

    if !is_connection_wireless(connection).await? {
        return Ok(());
    }

    connection
        .handshake::<FileControlReplyPacket>(
            Duration::from_secs(2),
            3,
            FileControlPacket::new(FileControlGroup::Radio(RadioChannel::Download)),
        )
        .await?
        .payload?;

    // Wait for controller to drop off pit channel so we know the switch has begun.
    let disconnect_deadline = Instant::now() + Duration::from_secs(8);
    loop {
        if cancel.is_some_and(CancellationToken::is_cancelled) {
            return Err(V5Error::Cancelled);
        }
        let reply = connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_millis(250),
                0,
                RadioStatusPacket::new(()),
            )
            .await;
        // A fast switch can finish between polls without a visible disconnect.
        match reply {
            Ok(status)
                if status
                    .payload
                    .as_ref()
                    .is_ok_and(|p| p.channel == RADIO_CHANNEL_DOWNLOAD) =>
            {
                return Ok(());
            }
            Ok(status) if status.payload.is_ok() => {}
            _ => break,
        }
        if Instant::now() >= disconnect_deadline {
            return Err(V5Error::RadioChannelDisconnectTimeout);
        }
        sleep(RADIO_POLL_INTERVAL).await;
    }

    // Wait for the controller to come back on download channel (channel == 5).
    let reconnect_deadline = Instant::now() + Duration::from_secs(8);
    loop {
        if cancel.is_some_and(CancellationToken::is_cancelled) {
            return Err(V5Error::Cancelled);
        }
        match connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_millis(250),
                0,
                RadioStatusPacket::new(()),
            )
            .await
        {
            Ok(reply) => match reply.payload {
                Ok(payload) if payload.channel == RADIO_CHANNEL_DOWNLOAD => return Ok(()),
                Err(nack) => return Err(V5Error::Nack(nack)),
                Ok(_) => {}
            },
            Err(err) => {
                // If the OS/USB hub re-enumerated the controller during channel switch,
                // reopen the serial handle instead of polling a dead descriptor.
                let is_timeout = err.to_string().to_ascii_lowercase().contains("timeout");
                if !is_timeout && let Ok((reopened, _)) = open_device(preferred_port) {
                    *connection = reopened;
                }
            }
        }
        if Instant::now() >= reconnect_deadline {
            return Err(V5Error::RadioChannelReconnectTimeout);
        }
        sleep(RADIO_POLL_INTERVAL).await;
    }
}
