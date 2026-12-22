use std::{
    io,
    path::Path,
    sync::{Arc, Mutex},
};

use ozton_diagnostics::wire::transport::Receiver;
use ozton_sim_core::protocol::{
    decode_joints, decode_score, TruthSnapshot, WirePiece, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS,
    MSG_PIECES, MSG_SCORE, MSG_SERIAL, MSG_TRUTH,
};

use super::{SimStatus, SimView};
use crate::desktop_capture::Recording;

pub(super) struct Capture {
    pub file: Recording,
    receiver: Receiver,
}

impl Capture {
    pub fn open(path: &Path, view: Arc<Mutex<Arc<SimView>>>) -> io::Result<Self> {
        let mut source = Vec::new();
        ozton_sim_opt::recording::SimulationClock::new()?.encode_source(&mut source)?;
        Ok(Self {
            file: Recording::open(path, view, "sim", &source)?,
            receiver: Receiver::default(),
        })
    }

    pub fn push_transport(&mut self, data: &[u8]) -> io::Result<()> {
        let file = &mut self.file;
        let mut result = Ok(());
        self.receiver.push(data, |packet| {
            if result.is_ok() {
                result = file.append(packet.bytes());
            }
        });
        file.set_rejected(self.receiver.rejected);
        result
    }

    pub fn append_event(&mut self, encoded: io::Result<()>, bytes: &[u8]) -> io::Result<()> {
        match encoded {
            Ok(()) => self.file.append(bytes),
            Err(error) => {
                crate::desktop_journal::event(
                    "ERROR",
                    "sim",
                    format!("encoding simulation telemetry: {error}"),
                );
                Ok(())
            }
        }
    }
}

pub(super) fn record(
    capture: &mut Option<Capture>,
    write: impl FnOnce(&mut Capture) -> io::Result<()>,
) {
    if let Some(Err(error)) = capture.as_mut().map(write) {
        crate::desktop_journal::event(
            "ERROR",
            "sim",
            format!("writing simulation recording: {error}"),
        );
        *capture = None;
    }
}

pub(super) struct Telemetry {
    last_time_us: u64,
    last_pieces_log_us: u64,
    wire_buf: Vec<u8>,
    snapshots: crate::sim_events::SnapshotEncoder,
}

impl Telemetry {
    pub fn new() -> Self {
        Self {
            last_time_us: 0,
            last_pieces_log_us: 0,
            wire_buf: Vec::with_capacity(4096),
            snapshots: crate::sim_events::SnapshotEncoder::default(),
        }
    }

    pub fn receive(
        &mut self,
        kind: u8,
        body: &[u8],
        status: &Mutex<SimStatus>,
        capture: &mut Option<Capture>,
    ) {
        match kind {
            MSG_SERIAL => {
                record(capture, |cap| cap.push_transport(body));
            }
            ozton_sim_core::protocol::MSG_STATS => {
                if let (Some(stats), Ok(mut st)) =
                    (ozton_sim_core::protocol::decode_stats(body), status.lock())
                {
                    let stats = std::sync::Arc::new(stats);
                    st.stats = Some(stats.clone());
                    drop(st);
                    record(capture, |cap| {
                        let encoded = ozton_sim_opt::recording::encode_stats_frame(
                            &mut self.wire_buf,
                            self.last_time_us,
                            &stats,
                        );
                        cap.append_event(encoded, &self.wire_buf)
                    });
                }
            }
            MSG_TRUTH => {
                if let Some(snap) = TruthSnapshot::decode(body) {
                    self.last_time_us = snap.time_us;
                    if let Ok(mut st) = status.lock() {
                        let stats = st.stats.take();
                        *st = SimStatus {
                            stats,
                            ..SimStatus::from(&snap)
                        };
                    }
                    record(capture, |cap| {
                        let encoded = self.snapshots.encode(&mut self.wire_buf, &snap);
                        cap.append_event(encoded, &self.wire_buf)
                    });
                }
            }
            MSG_PIECES => {
                if self.last_pieces_log_us == 0
                    || self.last_time_us.saturating_sub(self.last_pieces_log_us) >= 65_000
                {
                    self.last_pieces_log_us = self.last_time_us;
                    record(capture, |cap| {
                        let encoded = crate::sim_events::encode_pieces_frame(
                            &mut self.wire_buf,
                            self.last_time_us,
                            &WirePiece::decode_batch(body),
                        );
                        cap.append_event(encoded, &self.wire_buf)
                    });
                }
            }
            MSG_JOINTS => {
                record(capture, |cap| {
                    let encoded = crate::sim_events::encode_joints_frame(
                        &mut self.wire_buf,
                        self.last_time_us,
                        &decode_joints(body),
                    );
                    cap.append_event(encoded, &self.wire_buf)
                });
            }
            MSG_BODIES => {
                record(capture, |cap| {
                    let encoded = crate::sim_events::encode_chunked_frame(
                        &mut self.wire_buf,
                        crate::sim_events::KIND_SIM_BODIES,
                        self.last_time_us,
                        body,
                    );
                    cap.append_event(encoded, &self.wire_buf)
                });
            }
            MSG_DISPLAY => {
                record(capture, |cap| {
                    let encoded = crate::sim_events::encode_display_frames(
                        &mut self.wire_buf,
                        self.last_time_us,
                        body,
                    );
                    cap.append_event(encoded, &self.wire_buf)
                });
            }
            MSG_SCORE => {
                record(capture, |cap| {
                    if let Some(decoded) = decode_score(body) {
                        let encoded = crate::sim_events::encode_score_frame(
                            &mut self.wire_buf,
                            self.last_time_us,
                            &decoded,
                        );
                        cap.append_event(encoded, &self.wire_buf)?;
                    }
                    Ok(())
                });
            }
            _ => {}
        }
    }
}
