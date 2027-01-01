//! Recording metadata and decoding for simulator observations.
use ozton_log as wire;
pub use ozton_simulator::recording::*;
mod association {
    use std::collections::BTreeMap;

    use ozton_log::Source;

    use crate::{
        log::{Row, Session},
        AnalysisError,
    };

    /// Reject contradictory declarations even if the truth and hardware use
    /// different stream IDs or arrive after the input was attached.
    #[derive(Default)]
    pub(crate) struct Associations {
        simulated: BTreeMap<String, bool>,
    }

    impl Associations {
        pub(crate) fn observe(&mut self, entity: &str, row: &Row) -> Result<(), AnalysisError> {
            let simulated = match row.kind.as_str() {
                Source::KIND => Source::from_fields(row.fields()) == Some(Source::Simulation),
                "ROBOT_POSE" if row.pose_role() == Some("truth") => true,
                _ => return Ok(()),
            };
            self.check(entity, simulated)
        }

        pub(crate) fn session(
            &mut self,
            entity: &str,
            session: &Session,
        ) -> Result<(), AnalysisError> {
            for source in session.stream_sources.values().flatten() {
                self.check(entity, *source == Source::Simulation)?;
            }
            if session.pose_tracks.contains_key(super::TRUTH_POSE_STREAM) {
                self.check(entity, true)?;
            }
            Ok(())
        }

        fn check(&mut self, entity: &str, simulated: bool) -> Result<(), AnalysisError> {
            match self.simulated.get(entity) {
                Some(&previous) if previous != simulated => {
                    return Err(format!(
                        "Simulation and physical observations cannot share entity {entity}"
                    )
                    .into())
                }
                Some(_) => {}
                None => {
                    self.simulated.insert(entity.to_owned(), simulated);
                }
            }
            Ok(())
        }
    }
}
pub(crate) use association::Associations;
mod encode {
    use std::{io, time::Duration};

    use ozton_log::{self as wire, StreamId};

    use crate::log::Row;

    /// Rebuild native payloads without injecting computed playback time or t_ms.
    pub(super) fn encode_row(out: &mut Vec<u8>, stream: StreamId, row: &Row) -> io::Result<()> {
        if let Some(original) = &row.original {
            if original.stream_id() != row.stream_id {
                return wire::remap_stream(out, original, stream);
            }
            return wire::mixed::encode_original(out, stream, original);
        }
        let time = row.timestamp_us.map(Duration::from_micros);
        let fields = row
            .fields()
            .filter(|(key, _)| *key != "t_ms" || time.is_none());
        wire::encode_in(out, stream, &row.kind, time, fields)
    }
}
mod input;
mod mixed;
pub use input::{InputInfo, MixedInput};
pub use mixed::{save_mixed, MixedWriter};
mod clock {
    use std::io;

    use ozton_log::{self as wire, Value};

    /// Identifies a single simulator run's elapsed clock.
    pub struct SimulationClock {
        clock_id: String,
        robot: Option<String>,
        game_id: Option<&'static str>,
        field_id: Option<String>,
    }

    impl SimulationClock {
        pub fn new(robot: Option<&str>) -> io::Result<Self> {
            let mut bytes = [0; 16];
            getrandom::fill(&mut bytes).map_err(io::Error::other)?;
            Ok(Self {
                clock_id: format!("{:032x}", u128::from_be_bytes(bytes)),
                robot: robot.map(str::to_owned),
                game_id: None,
                field_id: None,
            })
        }

        pub fn with_game(mut self, game: ozton_simulator::games::ProjectGame) -> Self {
            self.game_id = Some(game.id());
            self
        }
        pub fn with_field(mut self, field_id: &str) -> Self {
            self.field_id = Some(field_id.to_owned());
            self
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
                    ("clock", Value::Text(wire::ELAPSED_CLOCK)),
                    ("clock_id", Value::Text(&self.clock_id)),
                    ("firmware_clock", Value::Text(wire::TRACKING_CLOCK)),
                ]
                .into_iter()
                .chain(
                    self.robot
                        .as_deref()
                        .map(|name| ("robot", Value::Text(name))),
                )
                .chain(self.game_id.map(|id| ("game", Value::Text(id))))
                .chain(
                    self.field_id
                        .as_deref()
                        .map(|id| ("field", Value::Text(id))),
                ),
            )?;
            out.extend(packet);
            Ok(())
        }
    }
}
pub use clock::SimulationClock;

pub const TRUTH_POSE_STREAM: &str = "ROBOT_POSE [source=truth]";
pub fn decode_display_chunks<'a>(
    chunks: impl IntoIterator<Item = &'a [u8]>,
) -> Option<(u16, u16, Vec<u8>)> {
    wire::display::decode_display_rgba(&decode_chunks(chunks)?)
}

pub fn decode_chunks<'a>(chunks: impl IntoIterator<Item = &'a [u8]>) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    for chunk in chunks {
        if chunk.len() > RECORDING_CHUNK_BYTES {
            return None;
        }
        bytes.extend_from_slice(chunk);
    }
    Some(bytes)
}

#[cfg(test)]
mod tests;
