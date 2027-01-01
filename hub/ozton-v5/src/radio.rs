//! cargo-v5 4bb07714 src/connection.rs (MIT, see LICENSE-cargo-v5).
use std::time::Duration;

use tokio::time::{sleep, timeout};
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
    error::{V5Error, V5Result},
};

const RADIO_CHANNEL_DOWNLOAD: u8 = 5;
const RADIO_CHANNEL_STUCK: u8 = 9;
const RADIO_CHANNEL_BLUETOOTH: u8 = 245;
const RADIO_POLL_INTERVAL: Duration = Duration::from_millis(250);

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
    let switch = async {
        let Ok(radio_status) = connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_secs(2),
                3,
                RadioStatusPacket::new(()),
            )
            .await?
            .payload
        else {
            return Ok(());
        };
        match radio_status.channel {
            RADIO_CHANNEL_STUCK => return Err(V5Error::RadioChannelStuck),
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
        timeout(Duration::from_secs(8), async {
            while connection
                .handshake::<RadioStatusReplyPacket>(
                    RADIO_POLL_INTERVAL,
                    0,
                    RadioStatusPacket::new(()),
                )
                .await
                .is_ok()
            {
                sleep(RADIO_POLL_INTERVAL).await;
            }
        })
        .await
        .map_err(|_| V5Error::RadioChannelDisconnectTimeout)?;
        timeout(Duration::from_secs(8), async {
            loop {
                if let Ok(reply) = connection
                    .handshake::<RadioStatusReplyPacket>(
                        RADIO_POLL_INTERVAL,
                        0,
                        RadioStatusPacket::new(()),
                    )
                    .await
                    && reply.payload?.channel == RADIO_CHANNEL_DOWNLOAD
                {
                    return Ok(());
                }
                sleep(RADIO_POLL_INTERVAL).await;
            }
        })
        .await
        .map_err(|_| V5Error::RadioChannelReconnectTimeout)?
    };
    if let Some(cancel) = cancel {
        tokio::select! {
            biased;
            () = cancel.cancelled() => Err(V5Error::Cancelled),
            result = switch => result,
        }
    } else {
        switch.await
    }
}
