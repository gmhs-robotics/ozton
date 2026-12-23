use std::collections::BTreeMap;

use ozton_analysis::log::Row;
use ozton_log::Packet;

#[derive(Clone, Default)]
pub(in crate::desktop_sim) struct HardwareReadings {
    pub battery_capacity: Option<f64>,
    pub motors: BTreeMap<u8, MotorReading>,
}

#[derive(Clone)]
pub(in crate::desktop_sim) struct MotorReading {
    pub temperature_c: Option<f64>,
    pub current_a: Option<f64>,
    pub rpm: Option<f64>,
    pub over_temp: bool,
    pub current_limited: bool,
}

impl HardwareReadings {
    pub(super) fn receive(&mut self, packet: &Packet) {
        match packet.kind() {
            "BATTERY" => {
                self.battery_capacity = Row::from_packet(packet, 0).num("capacity");
            }
            "MOTOR" => {
                let row = Row::from_packet(packet, 0);
                if let Some(port) = row
                    .unsigned("port")
                    .and_then(|port| u8::try_from(port).ok())
                {
                    self.motors.insert(
                        port,
                        MotorReading {
                            temperature_c: row.num("temp_c"),
                            current_a: row.num("current_a"),
                            rpm: row.num("rpm"),
                            over_temp: row.num("over_temp") == Some(1.0),
                            current_limited: row.num("current_limited") == Some(1.0),
                        },
                    );
                }
            }
            _ => {}
        }
    }
}
