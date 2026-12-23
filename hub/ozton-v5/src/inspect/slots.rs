//! Safe V5 program slot catalog decoding and bounded `slot_N.ini` inspection.
use std::{collections::HashMap, time::Duration};

use serde::{Deserialize, Serialize};
use vex_v5_serial::{
    Connection,
    commands::file::USER_PROGRAM_LOAD_ADDR,
    protocol::{
        Decode, DecodeError,
        cdc::cmds::USER_CDC,
        cdc2::{
            Cdc2ReplyPacket,
            ecmds::{SYS_C_INFO_14, SYS_C_INFO_58},
            file::{
                FileDataReadPacket, FileDataReadPayload, FileDataReadReplyContents,
                FileDataReadReplyPacket, FileExitAction, FileInitOption, FileTransferExitPacket,
                FileTransferExitReplyPacket, FileTransferInitializePacket,
                FileTransferInitializePayload, FileTransferInitializeReplyPacket,
                FileTransferOperation, FileTransferTarget, FileVendor,
            },
            system::{CatalogSlot1To4InfoPacket, CatalogSlot5To8InfoPacket},
        },
    },
    serial::SerialConnection,
};

use crate::{
    error::V5Result,
    metadata::{file_metadata, fixed_name},
    upload::brain_file_metadata,
};

const SLOT_TIMEOUT: Duration = Duration::from_millis(500);
const MAX_INI_BYTES: u32 = 4096;

type SafeSlot1To4ReplyPacket = Cdc2ReplyPacket<USER_CDC, SYS_C_INFO_14, SafeSlotInfoPayload>;
type SafeSlot5To8ReplyPacket = Cdc2ReplyPacket<USER_CDC, SYS_C_INFO_58, SafeSlotInfoPayload>;

/// Cached parsed fields from `slot_N.ini`, keyed by `ini_crc32` to avoid redundant reads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CachedSlotIni {
    pub ini_crc32: u32,
    pub name: Option<String>,
    pub description: Option<String>,
    pub ide: Option<String>,
}

/// Metadata reported for a single V5 Brain program slot (`1..=8`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SlotInfo {
    pub slot: u8,
    pub occupied: bool,
    pub name: Option<String>,
    pub description: Option<String>,
    pub ide: Option<String>,
    pub icon_number: Option<u16>,
    pub bin_bytes: Option<u32>,
    pub bin_crc32: Option<u32>,
    pub bin_timestamp: Option<i32>,
    pub ini_crc32: Option<u32>,
}

impl SlotInfo {
    pub fn empty(slot: u8) -> Self {
        Self {
            slot,
            occupied: false,
            name: None,
            description: None,
            ide: None,
            icon_number: None,
            bin_bytes: None,
            bin_crc32: None,
            bin_timestamp: None,
            ini_crc32: None,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct SafeSlotEntry {
    icon_number: u16,
    name: String,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct SafeSlotInfoPayload {
    flags: u8,
    slots: [SafeSlotEntry; 4],
}

// `vex-cdc` 0.1.1 defines `CatalogSlot*InfoReplyPacket` as a command packet and
// subtracts `name_length - 1` unchecked. Decode the reply safely here instead.
impl Decode for SafeSlotInfoPayload {
    fn decode(data: &mut &[u8]) -> Result<Self, DecodeError> {
        let flags = u8::decode(data)?;
        let mut slots: [SafeSlotEntry; 4] = Default::default();
        for entry in &mut slots {
            if data.len() < 3 {
                break;
            }
            let icon_number = u16::decode(data)?;
            let name_length = usize::from(u8::decode(data)?).min(data.len());
            let raw = &data[..name_length];
            *data = &data[name_length..];
            let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
            entry.icon_number = icon_number;
            entry.name = String::from_utf8_lossy(&raw[..end]).trim().to_owned();
        }
        Ok(Self { flags, slots })
    }
}

pub(super) async fn query_slot_catalog(
    conn: &mut SerialConnection,
    slots: &mut [SlotInfo; 8],
) -> V5Result<()> {
    let low = conn
        .handshake::<SafeSlot1To4ReplyPacket>(SLOT_TIMEOUT, 1, CatalogSlot1To4InfoPacket::new(()))
        .await?
        .payload?;
    apply_catalog_group(slots, 0, &low);

    let high = conn
        .handshake::<SafeSlot5To8ReplyPacket>(SLOT_TIMEOUT, 1, CatalogSlot5To8InfoPacket::new(()))
        .await?
        .payload?;
    apply_catalog_group(slots, 4, &high);
    Ok(())
}

fn apply_catalog_group(slots: &mut [SlotInfo; 8], base: usize, payload: &SafeSlotInfoPayload) {
    for (idx, entry) in payload.slots.iter().enumerate() {
        let occupied = payload.flags & (1u8 << idx) != 0;
        let slot = &mut slots[base + idx];
        slot.occupied = occupied;
        if occupied {
            slot.icon_number = Some(entry.icon_number);
            if !entry.name.is_empty() {
                slot.name = Some(entry.name.clone());
            }
        }
    }
}

pub(super) async fn query_slot_files(
    conn: &mut SerialConnection,
    slots: &mut [SlotInfo; 8],
    ini_cache: &HashMap<u8, CachedSlotIni>,
    warnings: &mut Vec<String>,
) {
    for slot in slots.iter_mut() {
        let bin_name = format!("slot_{}.bin", slot.slot);
        let ini_name = format!("slot_{}.ini", slot.slot);

        let Ok(bin_fixed) = fixed_name(&bin_name) else {
            continue;
        };
        if let Ok(Some(meta)) = brain_file_metadata(conn, bin_fixed).await {
            slot.occupied = true;
            slot.bin_bytes = Some(meta.size);
            slot.bin_crc32 = Some(meta.crc32);
            slot.bin_timestamp = Some(meta.metadata.timestamp);
        }

        if !slot.occupied {
            continue;
        }

        let Ok(ini_fixed) = fixed_name(&ini_name) else {
            continue;
        };
        let Ok(Some(ini_meta)) = brain_file_metadata(conn, ini_fixed.clone()).await else {
            continue;
        };
        slot.ini_crc32 = Some(ini_meta.crc32);
        if let Some(cached) = ini_cache.get(&slot.slot)
            && cached.ini_crc32 == ini_meta.crc32
        {
            if slot.name.is_none() {
                slot.name.clone_from(&cached.name);
            }
            slot.description.clone_from(&cached.description);
            slot.ide.clone_from(&cached.ide);
            continue;
        }

        if ini_meta.size == 0 || ini_meta.size > MAX_INI_BYTES {
            continue;
        }
        match read_user_file_bytes(conn, ini_fixed, ini_meta.size).await {
            Ok(bytes) => {
                let parsed = parse_slot_ini(&String::from_utf8_lossy(&bytes));
                if slot.name.is_none() {
                    slot.name = parsed.name;
                }
                slot.description = parsed.description;
                slot.ide = parsed.ide;
            }
            Err(err) => warnings.push(format!("{ini_name}: {err}")),
        }
    }
}

/// Parsed fields extracted from a VEXos `slot_N.ini` catalog file.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct ParsedIni {
    pub ide: Option<String>,
    pub name: Option<String>,
    pub description: Option<String>,
    pub icon_number: Option<u16>,
}

/// Extracts `ide`, `name`, `description`, and icon number from a `slot_N.ini` file.
pub fn parse_slot_ini(text: &str) -> ParsedIni {
    let mut parsed = ParsedIni::default();
    for line in text.lines() {
        let Some((key, value)) = line.split_once('=') else {
            continue;
        };
        let value = value.trim();
        if value.is_empty() {
            continue;
        }
        match key.trim().to_ascii_lowercase().as_str() {
            "ide" => parsed.ide = Some(value.to_owned()),
            "name" => parsed.name = Some(value.to_owned()),
            "description" => parsed.description = Some(value.to_owned()),
            "icon" => {
                if let Some(digits) = value
                    .strip_prefix("USER")
                    .and_then(|s| s.strip_suffix("x.bmp"))
                    .and_then(|s| s.parse::<u16>().ok())
                {
                    parsed.icon_number = Some(digits);
                }
            }
            _ => {}
        }
    }
    parsed
}

async fn read_user_file_bytes(
    conn: &mut SerialConnection,
    file_name: vex_v5_serial::protocol::FixedString<23>,
    expected_size: u32,
) -> V5Result<Vec<u8>> {
    let init = conn
        .handshake::<FileTransferInitializeReplyPacket>(
            SLOT_TIMEOUT,
            2,
            FileTransferInitializePacket::new(FileTransferInitializePayload {
                operation: FileTransferOperation::Read,
                target: FileTransferTarget::Qspi,
                vendor: FileVendor::User,
                options: FileInitOption::None,
                file_size: expected_size,
                write_file_crc: 0,
                load_address: USER_PROGRAM_LOAD_ADDR,
                metadata: file_metadata("ini")?,
                file_name,
            }),
        )
        .await?
        .payload?;

    let target_len = init.file_size.min(MAX_INI_BYTES) as usize;
    let chunk_size = init.window_size.clamp(4, 240);
    let mut out = Vec::with_capacity(target_len);
    let mut offset = 0u32;

    while out.len() < target_len {
        let reply = conn
            .handshake::<FileDataReadReplyPacket>(
                SLOT_TIMEOUT,
                2,
                FileDataReadPacket::new(FileDataReadPayload {
                    address: USER_PROGRAM_LOAD_ADDR.saturating_add(offset),
                    size: chunk_size,
                }),
            )
            .await?;
        let chunk = match reply.payload.contents {
            FileDataReadReplyContents::Ack { data, .. } => data,
            FileDataReadReplyContents::Nack(ack) => {
                let _ = conn
                    .handshake::<FileTransferExitReplyPacket>(
                        SLOT_TIMEOUT,
                        1,
                        FileTransferExitPacket::new(FileExitAction::DoNothing),
                    )
                    .await;
                return Err(crate::error::V5Error::Nack(ack));
            }
        };
        if chunk.is_empty() {
            break;
        }
        let remaining = target_len.saturating_sub(out.len());
        let take = chunk.len().min(remaining);
        out.extend_from_slice(&chunk[..take]);
        offset = offset.saturating_add(chunk.len() as u32);
    }

    let _ = conn
        .handshake::<FileTransferExitReplyPacket>(
            SLOT_TIMEOUT,
            1,
            FileTransferExitPacket::new(FileExitAction::DoNothing),
        )
        .await;

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn safe_slot_decoder_handles_zero_length_and_empty_slots() {
        let bytes = [
            0b0000_0001u8,
            11,
            0, // icon 11 (little endian)
            6,
            b'o',
            b'z',
            b't',
            b'o',
            b'n',
            0,
            2,
            0,
            0, // zero name_length must not underflow
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let mut slice = bytes.as_slice();
        let decoded = SafeSlotInfoPayload::decode(&mut slice);
        assert!(decoded.is_ok());
        if let Ok(payload) = decoded {
            assert_eq!(payload.flags, 1);
            assert_eq!(payload.slots[0].icon_number, 11);
            assert_eq!(payload.slots[0].name, "ozton");
            assert_eq!(payload.slots[1].name, "");
        }
    }

    #[test]
    fn parses_slot_ini_fields() {
        let parsed = parse_slot_ini(
            "[project]\nide=vexide\n[program]\nname=override\nslot=0\nicon=USER011x.bmp\ndescription=Match robot\n",
        );
        assert_eq!(parsed.ide.as_deref(), Some("vexide"));
        assert_eq!(parsed.name.as_deref(), Some("override"));
        assert_eq!(parsed.description.as_deref(), Some("Match robot"));
        assert_eq!(parsed.icon_number, Some(11));
    }
}
