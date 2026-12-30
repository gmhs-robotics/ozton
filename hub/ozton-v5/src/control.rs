use std::time::Duration;

use vex_v5_serial::{
    Connection,
    protocol::cdc2::file::{
        FileErasePacket, FileErasePayload, FileEraseReplyPacket, FileLoadAction,
        FileLoadActionPacket, FileLoadActionPayload, FileLoadActionReplyPacket, FileVendor,
    },
    serial::{SerialConnection, SerialError},
};

use crate::{
    connection::open_device,
    error::{V5Error, V5Result},
    metadata::fixed_name,
};

/// Starts the program binary in `slot` (1..=8) on an already-open connection.
pub async fn run_slot(conn: &mut SerialConnection, slot: u8) -> V5Result<()> {
    load_action(conn, slot, FileLoadAction::Run).await
}

/// Stops execution of the program binary in `slot` (1..=8) on an already-open connection.
pub async fn stop_slot(conn: &mut SerialConnection, slot: u8) -> V5Result<()> {
    load_action(conn, slot, FileLoadAction::Stop).await
}

/// Opens USB/controller connection and launches `slot` (1..=8).
pub async fn run_slot_over_usb(preferred_port: Option<&str>, slot: u8) -> V5Result<String> {
    let (mut conn, info) = open_device(preferred_port)?;
    run_slot(&mut conn, slot).await?;
    Ok(info.system_port)
}

/// Opens USB/controller connection and stops `slot` (1..=8).
pub async fn stop_slot_over_usb(preferred_port: Option<&str>, slot: u8) -> V5Result<String> {
    let (mut conn, info) = open_device(preferred_port)?;
    stop_slot(&mut conn, slot).await?;
    Ok(info.system_port)
}

/// Erases `slot_N.bin`, `slot_N.ini`, and `slot_N.base.bin` (when present) from user flash.
pub async fn erase_slot(conn: &mut SerialConnection, slot: u8) -> V5Result<()> {
    if !(1..=8).contains(&slot) {
        return Err(V5Error::InvalidSlot(slot));
    }
    for name in [
        format!("slot_{slot}.bin"),
        format!("slot_{slot}.ini"),
        format!("slot_{slot}.base.bin"),
    ] {
        erase_user_file(conn, &name).await?;
    }
    Ok(())
}

pub(crate) async fn erase_user_file(
    conn: &mut impl Connection<Error = SerialError>,
    name: &str,
) -> V5Result<()> {
    let reply = conn
        .handshake::<FileEraseReplyPacket>(
            Duration::from_millis(800),
            2,
            FileErasePacket::new(FileErasePayload {
                vendor: FileVendor::User,
                reserved: 0,
                file_name: fixed_name(name)?,
            }),
        )
        .await?;
    if let Err(ack) = reply.payload
        && !matches!(ack, vex_v5_serial::protocol::cdc2::Cdc2Ack::NackProgramFile)
    {
        return Err(V5Error::Nack(ack));
    }
    Ok(())
}

/// Opens USB/controller connection and erases `slot` (1..=8) user files.
pub async fn erase_slot_over_usb(preferred_port: Option<&str>, slot: u8) -> V5Result<String> {
    let (mut conn, info) = open_device(preferred_port)?;
    erase_slot(&mut conn, slot).await?;
    Ok(info.system_port)
}

async fn load_action(
    conn: &mut SerialConnection,
    slot: u8,
    action: FileLoadAction,
) -> V5Result<()> {
    if !(1..=8).contains(&slot) {
        return Err(V5Error::InvalidSlot(slot));
    }
    conn.handshake::<FileLoadActionReplyPacket>(
        Duration::from_millis(800),
        3,
        FileLoadActionPacket::new(FileLoadActionPayload {
            vendor: FileVendor::User,
            action,
            file_name: fixed_name(format!("slot_{slot}.bin"))?,
        }),
    )
    .await?
    .payload?;
    Ok(())
}
