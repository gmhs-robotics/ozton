use super::*;

/// Expected device type on a V5 smart port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortDevice {
    Motor,
    Rotation,
    Inertial,
    Distance,
    Radio,
    Optical,
    Vision,
    AiVision,
    Electromagnet,
    Gps,
    Serial,
    AdiExpander,
}

#[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
impl PortDevice {
    const fn code(self) -> u32 {
        match self {
            Self::Motor => 2,
            Self::Rotation => 4,
            Self::Inertial => 6,
            Self::Distance => 7,
            Self::Radio => 8,
            Self::Vision => 11,
            Self::AdiExpander => 12,
            Self::Optical => 16,
            Self::Electromagnet => 17,
            Self::Gps => 20,
            Self::AiVision => 29,
            Self::Serial => 129,
        }
    }

    const fn checks_packets(self) -> bool {
        matches!(self, Self::Rotation | Self::Inertial | Self::Distance)
    }
}

/// Application-owned wiring description. Port numbers are one-based.
#[derive(Clone, Copy, Debug)]
pub struct ExpectedPort {
    pub port: u8,
    pub device: PortDevice,
    pub label: &'static str,
}

impl ExpectedPort {
    pub const fn new(port: u8, device: PortDevice, label: &'static str) -> Self {
        Self {
            port,
            device,
            label,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
pub(super) enum PortState {
    Empty,
    Connected,
    Checking,
    Stale,
    Missing,
    Wrong,
    Unexpected,
    Unavailable,
}

impl PortState {
    #[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
    fn classify(expected: Option<PortDevice>, actual: u32, packet: Option<bool>) -> Self {
        match expected {
            None if actual == 0 => Self::Empty,
            None => Self::Unexpected,
            Some(_) if actual == 0 => Self::Missing,
            Some(kind) if kind.code() != actual => Self::Wrong,
            Some(kind) if kind.checks_packets() => match packet {
                Some(true) => Self::Connected,
                Some(false) => Self::Stale,
                None => Self::Checking,
            },
            Some(_) => Self::Connected,
        }
    }

    pub(super) const fn fault(self) -> bool {
        matches!(
            self,
            Self::Missing | Self::Wrong | Self::Stale | Self::Unavailable
        )
    }

    pub(super) const fn text(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::Connected => "OK",
            Self::Checking => "Checking",
            Self::Stale => "No packets",
            Self::Missing => "Missing",
            Self::Wrong => "Wrong type",
            Self::Unexpected => "Unexpected",
            Self::Unavailable => "Unavailable",
        }
    }

    pub(super) const fn color(self) -> Color {
        match self {
            Self::Connected => Color::new(110, 224, 155),
            Self::Empty => Color::new(145, 145, 145),
            Self::Checking | Self::Unexpected => Color::new(255, 194, 90),
            _ => Color::new(255, 115, 115),
        }
    }
}

pub(super) struct PortInventory {
    pub(super) expected: [Option<ExpectedPort>; 21],
    pub(super) state: [PortState; 21],
    pub(super) actual: [u32; 21],
    timestamp: [Option<u32>; 21],
    last_packet: [Option<Instant>; 21],
    seen_packet: [bool; 21],
    last_scan: Option<Instant>,
    pub(super) open: bool,
}

impl PortInventory {
    pub(super) fn new(wiring: &'static [ExpectedPort]) -> Self {
        let mut expected = [None; 21];
        for &entry in wiring {
            if (1..=21).contains(&entry.port) {
                expected[usize::from(entry.port - 1)] = Some(entry);
            }
        }
        Self {
            expected,
            state: [PortState::Checking; 21],
            actual: [0; 21],
            timestamp: [None; 21],
            last_packet: [None; 21],
            seen_packet: [false; 21],
            last_scan: None,
            open: false,
        }
    }

    pub(super) fn reset(&mut self) {
        self.last_scan = None;
        self.timestamp = [None; 21];
        self.last_packet = [None; 21];
        self.seen_packet = [false; 21];
        self.state = [PortState::Checking; 21];
    }

    pub(super) fn scan(&mut self) -> bool {
        // Never poll the hardware in an enabled competition mode.
        if competition::mode() != CompetitionMode::Disabled {
            return false;
        }
        let now = Instant::now();
        if self
            .last_scan
            .is_some_and(|last| now.saturating_duration_since(last) < Duration::from_millis(250))
        {
            return false;
        }
        self.last_scan = Some(now);
        let old = self.state;
        let old_actual = self.actual;
        #[cfg(target_os = "vexos")]
        {
            use vex_sdk::{
                V5_DeviceType, V5_MAX_DEVICE_PORTS, vexDeviceGetByIndex, vexDeviceGetStatus,
                vexDeviceGetTimestamp,
            };
            let mut devices = [V5_DeviceType::kDeviceTypeNoSensor; V5_MAX_DEVICE_PORTS];
            // SAFETY: this is a read-only SDK inventory with the SDK-sized buffer.
            // No duplicate SmartPort owners are constructed.
            let count = unsafe { vexDeviceGetStatus(devices.as_mut_ptr()) };
            if count < 0 {
                self.state = [PortState::Unavailable; 21];
                return old != self.state;
            }
            for (i, device) in devices.iter().take(21).enumerate() {
                if competition::mode() != CompetitionMode::Disabled {
                    break;
                }
                let actual = device.0 as u32;
                self.actual[i] = actual;
                let expected = self.expected[i].map(|entry| entry.device);
                let mut packet = None;
                if expected.is_some_and(|kind| kind.code() == actual && kind.checks_packets()) {
                    // SAFETY: valid smart-port index and matching device table entry.
                    // Read packet timestamp only; do not modify the device.
                    let stamp = unsafe {
                        let handle = vexDeviceGetByIndex(i as u32);
                        (!handle.is_null()).then(|| vexDeviceGetTimestamp(handle))
                    };
                    if let Some(stamp) = stamp {
                        if self.timestamp[i].is_some_and(|last| last != stamp) {
                            self.last_packet[i] = Some(now);
                            self.seen_packet[i] = true;
                            packet = Some(true);
                        } else if let Some(last) = self.last_packet[i] {
                            if now.saturating_duration_since(last) >= Duration::from_secs(1) {
                                packet = Some(false);
                            } else if self.seen_packet[i] {
                                packet = Some(true);
                            }
                        }
                        if self.timestamp[i].is_none() {
                            self.last_packet[i] = Some(now);
                        }
                        self.timestamp[i] = Some(stamp);
                    } else {
                        packet = Some(false);
                    }
                } else {
                    self.timestamp[i] = None;
                    self.last_packet[i] = None;
                    self.seen_packet[i] = false;
                }
                self.state[i] = PortState::classify(expected, actual, packet);
            }
        }
        #[cfg(not(target_os = "vexos"))]
        {
            self.state = [PortState::Unavailable; 21];
        }
        old != self.state || old_actual != self.actual
    }

    pub(super) fn faults(&self) -> usize {
        self.expected
            .iter()
            .zip(self.state)
            .filter(|(expected, state)| expected.is_some() && state.fault())
            .count()
    }

    pub(super) fn pending(&self) -> usize {
        self.expected
            .iter()
            .zip(self.state)
            .filter(|(expected, state)| expected.is_some() && *state == PortState::Checking)
            .count()
    }

    pub(super) fn device_label(code: u32) -> &'static str {
        match code {
            0 => "Unused",
            2 => "Motor",
            4 => "Rotation",
            6 => "Inertial",
            7 => "Distance",
            8 => "Radio",
            11 => "Vision",
            12 => "ADI",
            16 => "Optical",
            20 => "GPS",
            29 => "AI Vision",
            _ => "Other",
        }
    }
}
