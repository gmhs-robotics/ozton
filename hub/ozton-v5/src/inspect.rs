//! Read-only V5 Brain and Controller hardware inspection over CDC/CDC2.
mod slots;

use std::{collections::HashMap, time::Duration};

use serde::{Deserialize, Serialize};
pub use slots::{CachedSlotIni, SlotInfo, parse_slot_ini};
use slots::{query_slot_catalog, query_slot_files};
use vex_v5_serial::{
    Connection,
    protocol::{
        FixedString, Version,
        cdc::{ProductFlags, ProductType, SystemVersionPacket, SystemVersionReplyPacket},
        cdc2::system::{
            DeviceStatusPacket, DeviceStatusReplyPacket, DeviceType, KeyValueLoadPacket,
            KeyValueLoadReplyPacket, LogStatusPacket, LogStatusReplyPacket, RadioStatusPacket,
            RadioStatusReplyPacket, SystemFlags, SystemFlagsPacket, SystemFlagsReplyPacket,
            SystemStatusPacket, SystemStatusReplyPacket,
        },
    },
    serial::SerialConnection,
};

use crate::{
    connection::{V5DeviceInfo, open_device},
    error::V5Result,
};

const QUICK_TIMEOUT: Duration = Duration::from_millis(450);

/// Link topology between the host computer, V5 Controller, and V5 Brain.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControllerLink {
    /// Connected straight to the V5 Brain over USB (no controller query path).
    #[default]
    DirectBrain,
    /// Connected to a V5 Controller that is cabled (tethered) to the Brain.
    Tethered,
    /// Connected to a V5 Controller linked wirelessly to the Brain.
    Wireless,
    /// Connected to a V5 Controller with no Brain link detected.
    ControllerOnly,
}

/// Summary of a smart-port device reported by `DEV_STATUS`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConnectedSmartDevice {
    pub port: u8,
    pub kind: String,
    pub version: u16,
    pub boot_version: u16,
    pub beta_version: u8,
}

/// Point-in-time read-only status snapshot of a connected V5 Brain or Controller.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct V5BrainSnapshot {
    pub device: V5DeviceInfo,
    pub product: String,
    pub link: ControllerLink,
    pub vexos_version: Option<String>,
    pub cpu0_version: Option<String>,
    pub cpu1_version: Option<String>,
    pub touch_version: Option<String>,
    pub serial_number: Option<u32>,
    pub brain_name: Option<String>,
    pub team_number: Option<String>,
    pub brain_battery_pct: Option<u8>,
    pub brain_charging: bool,
    pub controller_battery_pct: Option<u8>,
    pub has_partner_controller: bool,
    pub partner_battery_pct: Option<u8>,
    pub radio_connected: bool,
    pub radio_channel: Option<u8>,
    pub radio_quality: Option<u16>,
    pub radio_strength: Option<i16>,
    pub running_slot: Option<u8>,
    pub running_system_program: Option<String>,
    pub slots: [SlotInfo; 8],
    pub smart_devices: Vec<ConnectedSmartDevice>,
    pub event_log_count: Option<u32>,
    pub warnings: Vec<String>,
}

impl V5BrainSnapshot {
    /// Converts current slot metadata into a CRC cache for subsequent lightweight probes.
    pub fn ini_cache(&self) -> HashMap<u8, CachedSlotIni> {
        let mut out = HashMap::new();
        for slot in &self.slots {
            if let Some(crc) = slot.ini_crc32 {
                out.insert(
                    slot.slot,
                    CachedSlotIni {
                        ini_crc32: crc,
                        name: slot.name.clone(),
                        description: slot.description.clone(),
                        ide: slot.ide.clone(),
                    },
                );
            }
        }
        out
    }
}

/// Connects to `preferred_port` (or auto-selects Brain before Controller), queries status,
/// and drops the serial handle immediately when finished.
pub async fn probe_device(
    preferred_port: Option<&str>,
    include_slot_details: bool,
    ini_cache: &HashMap<u8, CachedSlotIni>,
) -> V5Result<V5BrainSnapshot> {
    let (mut conn, info) = open_device(preferred_port)?;
    probe_connection(&mut conn, info, include_slot_details, ini_cache).await
}

/// Queries status metadata over an already-open serial connection.
pub async fn probe_connection(
    conn: &mut SerialConnection,
    device: V5DeviceInfo,
    include_slot_details: bool,
    ini_cache: &HashMap<u8, CachedSlotIni>,
) -> V5Result<V5BrainSnapshot> {
    let mut snap = V5BrainSnapshot {
        device,
        product: "V5 Device".to_owned(),
        link: ControllerLink::DirectBrain,
        vexos_version: None,
        cpu0_version: None,
        cpu1_version: None,
        touch_version: None,
        serial_number: None,
        brain_name: None,
        team_number: None,
        brain_battery_pct: None,
        brain_charging: false,
        controller_battery_pct: None,
        has_partner_controller: false,
        partner_battery_pct: None,
        radio_connected: false,
        radio_channel: None,
        radio_quality: None,
        radio_strength: None,
        running_slot: None,
        running_system_program: None,
        slots: std::array::from_fn(|i| SlotInfo::empty((i + 1) as u8)),
        smart_devices: Vec::new(),
        event_log_count: None,
        warnings: Vec::new(),
    };

    let mut is_controller = false;
    let mut controller_linked = true;
    match conn
        .handshake::<SystemVersionReplyPacket>(QUICK_TIMEOUT, 1, SystemVersionPacket::new(()))
        .await
    {
        Ok(reply) => {
            let p = reply.payload;
            snap.product = product_label(p.product_type).to_owned();
            if p.product_type == ProductType::Controller {
                is_controller = true;
                controller_linked = p
                    .flags
                    .intersects(ProductFlags::CONNECTED_CABLE | ProductFlags::CONNECTED_WIRELESS);
                snap.link = if p.flags.contains(ProductFlags::CONNECTED_CABLE) {
                    ControllerLink::Tethered
                } else if p.flags.contains(ProductFlags::CONNECTED_WIRELESS) {
                    ControllerLink::Wireless
                } else {
                    ControllerLink::ControllerOnly
                };
            } else {
                snap.vexos_version = Some(format_version(p.version));
                snap.link = ControllerLink::DirectBrain;
            }
        }
        Err(err) => snap.warnings.push(format!("version query: {err}")),
    }

    if is_controller && !controller_linked {
        return Ok(snap);
    }

    if let Ok(reply) = conn
        .handshake::<SystemFlagsReplyPacket>(QUICK_TIMEOUT, 1, SystemFlagsPacket::new(()))
        .await
        && let Ok(flags) = reply.payload
    {
        apply_system_flags(&mut snap, &flags, is_controller);
    }

    if let Ok(reply) = conn
        .handshake::<RadioStatusReplyPacket>(QUICK_TIMEOUT, 1, RadioStatusPacket::new(()))
        .await
        && let Ok(radio) = reply.payload
    {
        snap.radio_connected = radio.device != 0;
        snap.radio_channel = Some(radio.channel);
        snap.radio_quality = Some(radio.quality.min(100));
        snap.radio_strength = Some(radio.strength);
    }

    if let Ok(reply) = conn
        .handshake::<SystemStatusReplyPacket>(QUICK_TIMEOUT, 1, SystemStatusPacket::new(()))
        .await
        && let Ok(status) = reply.payload
    {
        if let Some(sys) = status.system_version {
            snap.vexos_version = Some(format_version(sys));
        }
        snap.cpu0_version = Some(format_version(status.cpu0_version));
        snap.cpu1_version = Some(format_version(status.cpu1_version));
        snap.touch_version = Some(format_version(status.touch_version));
        if let Some(details) = status.details {
            snap.serial_number = Some(details.ssn);
        }
    }

    snap.brain_name = read_kv(conn, "robotname").await;
    snap.team_number = read_kv(conn, "teamnumber").await;

    if let Ok(reply) = conn
        .handshake::<LogStatusReplyPacket>(QUICK_TIMEOUT, 1, LogStatusPacket::new(()))
        .await
        && let Ok(log_status) = reply.payload
    {
        snap.event_log_count = Some(log_status.count);
    }

    if let Ok(reply) = conn
        .handshake::<DeviceStatusReplyPacket>(QUICK_TIMEOUT, 1, DeviceStatusPacket::new(()))
        .await
        && let Ok(dev_status) = reply.payload
    {
        snap.smart_devices = dev_status
            .devices
            .into_iter()
            .filter(|d| d.device_type != DeviceType::NoSensor)
            .map(|d| ConnectedSmartDevice {
                port: d.port,
                kind: device_type_label(d.device_type).to_owned(),
                version: d.version,
                boot_version: d.boot_version,
                beta_version: d.beta_version,
            })
            .collect();
        snap.smart_devices.sort_by_key(|d| d.port);
    }

    if let Err(err) = query_slot_catalog(conn, &mut snap.slots).await {
        snap.warnings.push(format!("slot catalog: {err}"));
    }
    if include_slot_details {
        query_slot_files(conn, &mut snap.slots, ini_cache, &mut snap.warnings).await;
    }

    Ok(snap)
}

/// Decodes VEXos `SystemFlags` bit positions and nibble-packed battery readings.
///
/// Note: `vex-cdc` documents `flags` MSB-first (bit 24 = `1 << 8`, verified for tethered
/// controllers in `radio.rs`) and `byte_1` / `byte_2` as upper/lower 4-bit steps of 8%.
fn apply_system_flags(snap: &mut V5BrainSnapshot, flags: &SystemFlags, is_controller: bool) {
    const BIT_CHARGING: u32 = 1 << 17;
    const BIT_HAS_PARTNER: u32 = 1 << 13;
    const BIT_RADIO_CONNECTED: u32 = 1 << 10;
    const BIT_TETHERED: u32 = 1 << 8;

    snap.brain_charging = flags.flags & BIT_CHARGING != 0;
    snap.has_partner_controller = flags.flags & BIT_HAS_PARTNER != 0;
    if flags.flags & BIT_RADIO_CONNECTED != 0 {
        snap.radio_connected = true;
    }
    if is_controller && flags.flags & BIT_TETHERED != 0 {
        snap.link = ControllerLink::Tethered;
    }

    let brain_pct = ((flags.byte_1 >> 4) & 0x0F).saturating_mul(8).min(100);
    let ctrl_pct = (flags.byte_1 & 0x0F).saturating_mul(8).min(100);
    let partner_pct = (flags.byte_2 & 0x0F).saturating_mul(8).min(100);

    snap.brain_battery_pct = Some(brain_pct);
    if is_controller || snap.radio_connected || ctrl_pct > 0 {
        snap.controller_battery_pct = Some(ctrl_pct);
    }
    if snap.has_partner_controller {
        snap.partner_battery_pct = Some(partner_pct);
    }

    match flags.current_program {
        1..=8 => snap.running_slot = Some(flags.current_program),
        129 => snap.running_system_program = Some("Clawbot".to_owned()),
        145 => snap.running_system_program = Some("Driver".to_owned()),
        _ => {}
    }
}

async fn read_kv(conn: &mut SerialConnection, key: &str) -> Option<String> {
    let key = FixedString::new(key).ok()?;
    let reply = conn
        .handshake::<KeyValueLoadReplyPacket>(QUICK_TIMEOUT, 0, KeyValueLoadPacket::new(key))
        .await
        .ok()?;
    let val = reply.payload.ok()?;
    let trimmed = val.as_str().trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

fn format_version(v: Version) -> String {
    if v.beta > 0 {
        format!("{}.{}.{}-b{}", v.major, v.minor, v.build, v.beta)
    } else {
        format!("{}.{}.{}", v.major, v.minor, v.build)
    }
}

fn product_label(product: ProductType) -> &'static str {
    match product {
        ProductType::V5Brain => "V5 Brain",
        ProductType::ExpBrain => "EXP Brain",
        ProductType::Controller => "V5 Controller",
    }
}

fn device_type_label(kind: DeviceType) -> &'static str {
    match kind {
        DeviceType::NoSensor => "Empty",
        DeviceType::Motor => "Smart Motor",
        DeviceType::Led => "LED",
        DeviceType::AbsEncoder => "Rotation Sensor",
        DeviceType::CrMotor => "CR Motor",
        DeviceType::Imu => "Inertial Sensor",
        DeviceType::DistanceSensor => "Distance Sensor",
        DeviceType::Radio => "V5 Radio",
        DeviceType::TetheredController => "Controller",
        DeviceType::Brain => "Brain",
        DeviceType::VisionSensor => "Vision Sensor",
        DeviceType::AdiExpander => "3-Wire Expander",
        DeviceType::Res1Sensor => "Sensor (Res1)",
        DeviceType::Battery => "Battery",
        DeviceType::Res3Sensor => "Sensor (Res3)",
        DeviceType::OpticalSensor => "Optical Sensor",
        DeviceType::Magnet => "Electromagnet",
        DeviceType::GpsSensor => "GPS Sensor",
        DeviceType::AicameraSensor => "AI Camera",
        DeviceType::LightTower => "Light Tower",
        DeviceType::ArmDevice => "Workcell Arm",
        DeviceType::AiVisionSensor => "AI Vision Sensor",
        DeviceType::Pneumatic => "Pneumatics",
        DeviceType::BumperSensor => "Bumper",
        DeviceType::GyroSensor => "Gyro",
        DeviceType::SonarSensor => "Sonar",
        DeviceType::GenericSensor => "Generic Sensor",
        DeviceType::GenericSerial => "Generic Serial",
        DeviceType::UndefinedSensor => "Unknown",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::connection::DeviceKind;

    #[test]
    fn system_flags_extracts_batteries_and_running_slot() {
        let mut snap = V5BrainSnapshot {
            device: V5DeviceInfo {
                kind: DeviceKind::Brain,
                system_port: "/dev/ttyACM0".to_owned(),
                user_port: Some("/dev/ttyACM1".to_owned()),
            },
            product: "V5 Brain".to_owned(),
            link: ControllerLink::DirectBrain,
            vexos_version: None,
            cpu0_version: None,
            cpu1_version: None,
            touch_version: None,
            serial_number: None,
            brain_name: None,
            team_number: None,
            brain_battery_pct: None,
            brain_charging: false,
            controller_battery_pct: None,
            has_partner_controller: false,
            partner_battery_pct: None,
            radio_connected: false,
            radio_channel: None,
            radio_quality: None,
            radio_strength: None,
            running_slot: None,
            running_system_program: None,
            slots: std::array::from_fn(|i| SlotInfo::empty((i + 1) as u8)),
            smart_devices: Vec::new(),
            event_log_count: None,
            warnings: Vec::new(),
        };
        let flags = SystemFlags {
            flags: (1 << 17) | (1 << 13) | (1 << 10),
            byte_1: (11 << 4) | 9,
            byte_2: (10 << 4) | 7,
            current_program: 3,
        };
        apply_system_flags(&mut snap, &flags, false);
        assert!(snap.brain_charging);
        assert!(snap.has_partner_controller);
        assert!(snap.radio_connected);
        assert_eq!(snap.brain_battery_pct, Some(88));
        assert_eq!(snap.controller_battery_pct, Some(72));
        assert_eq!(snap.partner_battery_pct, Some(56));
        assert_eq!(snap.running_slot, Some(3));
    }
}
