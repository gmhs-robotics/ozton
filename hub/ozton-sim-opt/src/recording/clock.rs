use std::io;

use ozton_diagnostics::wire::{self, Value};

/// Identifies a single simulator run's elapsed clock.
pub struct SimulationClock(String);

impl SimulationClock {
    pub fn new() -> io::Result<Self> {
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).map_err(io::Error::other)?;
        Ok(Self(format!("{:032x}", u128::from_be_bytes(bytes))))
    }

    pub fn write_header(&self, mut file: impl io::Write) -> io::Result<()> {
        let mut packet = Vec::new();
        self.encode_source(&mut packet)?;
        file.write_all(wire::FILE_HEADER)?;
        file.write_all(&packet)
    }

    pub fn encode_source(&self, out: &mut Vec<u8>) -> io::Result<()> {
        // The emulated V5 system counters share the physics clock's origin.
        wire::encode(
            out,
            "RECORDING_SOURCE",
            None,
            [
                ("source", Value::Text("simulation")),
                ("clock", Value::Text(wire::SIMULATION_CLOCK)),
                ("clock_id", Value::Text(&self.0)),
                ("firmware_clock", Value::Text(wire::TRACKING_CLOCK)),
            ],
        )
    }
}
