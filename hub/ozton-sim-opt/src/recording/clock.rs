use std::io;

use ozton_log::{self as wire, Value};

/// Identifies a single simulator run's elapsed clock.
pub struct SimulationClock {
    clock_id: String,
    robot: Option<String>,
}

impl SimulationClock {
    pub fn new(robot: Option<&str>) -> io::Result<Self> {
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).map_err(io::Error::other)?;
        Ok(Self {
            clock_id: format!("{:032x}", u128::from_be_bytes(bytes)),
            robot: robot.map(str::to_owned),
        })
    }

    pub fn write_header(&self, mut file: impl io::Write) -> io::Result<()> {
        let mut packet = Vec::new();
        self.encode_source(&mut packet)?;
        file.write_all(wire::FILE_HEADER)?;
        file.write_all(&packet)
    }

    pub fn encode_source(&self, out: &mut Vec<u8>) -> io::Result<()> {
        // The emulated V5 system counters share the physics clock's origin.
        let mut packet = Vec::new();
        wire::Source::Simulation.encode(out, 0)?;
        wire::Source::Simulation.encode(&mut packet, super::PHYSICS_STREAM)?;
        out.extend_from_slice(&packet);
        wire::encode_in(
            &mut packet,
            super::PHYSICS_STREAM,
            "STREAM_CONTEXT",
            None,
            [
                ("clock", Value::Text(wire::SIMULATION_CLOCK)),
                ("clock_id", Value::Text(&self.clock_id)),
                ("firmware_clock", Value::Text(wire::TRACKING_CLOCK)),
            ]
            .into_iter()
            .chain(
                self.robot
                    .as_deref()
                    .map(|name| ("robot", Value::Text(name))),
            ),
        )?;
        out.extend(packet);
        Ok(())
    }
}
