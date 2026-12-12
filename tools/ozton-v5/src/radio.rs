use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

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

use crate::error::{V5Error, V5Result};

const RADIO_CHANNEL_DOWNLOAD: u8 = 5;
const RADIO_CHANNEL_STUCK: u8 = 9;
const RADIO_CHANNEL_BLUETOOTH: u8 = 245;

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
    cancel: Option<&Arc<AtomicBool>>,
) -> V5Result<()> {
    let Ok(reply) = connection
        .handshake::<RadioStatusReplyPacket>(Duration::from_secs(2), 3, RadioStatusPacket::new(()))
        .await
    else {
        return Ok(());
    };
    let Ok(status) = reply.payload else {
        return Ok(());
    };

    match status.channel {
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

    // Wait for controller to drop off pit channel so we know the switch has begun.
    let disconnect_deadline = Instant::now() + Duration::from_secs(8);
    loop {
        if cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
            return Err(V5Error::Cancelled);
        }
        let ok = connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_millis(250),
                0,
                RadioStatusPacket::new(()),
            )
            .await
            .is_ok();
        if !ok {
            break;
        }
        if Instant::now() >= disconnect_deadline {
            return Err(V5Error::RadioChannelDisconnectTimeout);
        }
        sleep(Duration::from_millis(250)).await;
    }

    // Wait for the controller to come back on download channel (channel == 5).
    let reconnect_deadline = Instant::now() + Duration::from_secs(8);
    loop {
        if cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
            return Err(V5Error::Cancelled);
        }
        if let Ok(reply) = connection
            .handshake::<RadioStatusReplyPacket>(
                Duration::from_millis(250),
                0,
                RadioStatusPacket::new(()),
            )
            .await
        {
            match reply.payload {
                Ok(payload) if payload.channel == RADIO_CHANNEL_DOWNLOAD => return Ok(()),
                Err(nack) => return Err(V5Error::Nack(nack)),
                Ok(_) => {}
            }
        }
        if Instant::now() >= reconnect_deadline {
            return Err(V5Error::RadioChannelReconnectTimeout);
        }
        sleep(Duration::from_millis(250)).await;
    }
}
