use std::time::Duration;

use vex_v5_serial::{
    Connection,
    protocol::cdc2::file::{
        FileLoadAction, FileLoadActionPacket, FileLoadActionPayload, FileLoadActionReplyPacket,
        FileVendor,
    },
    serial::SerialConnection,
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
