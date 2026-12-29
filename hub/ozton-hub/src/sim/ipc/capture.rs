use std::{
    io,
    path::Path,
    sync::{Arc, Mutex},
};

use ozton_analysis::recording::SimulationClock;
use ozton_log::Decoder;
use ozton_simulator::protocol::{
    decode_joints, decode_score, TruthSnapshot, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS, MSG_OZLOG,
    MSG_PIECES, MSG_SCORE, MSG_TRUTH,
};

use super::{SimStatus, SimView};
use crate::replay::capture::SimulationRecording;

pub(super) struct Capture {
    pub file: SimulationRecording,
}

impl Capture {
    pub fn open(
        path: &Path,
        view: Arc<Mutex<Arc<SimView>>>,
        clock: &SimulationClock,
    ) -> io::Result<Self> {
        let mut source = Vec::new();
        clock.encode_source(&mut source)?;
        Ok(Self {
            file: SimulationRecording::open(path, view, &source)?,
        })
    }
}

pub(super) fn record(
    capture: &mut io::Result<Capture>,
    write: impl FnOnce(&mut Capture) -> io::Result<()>,
) {
    if let Ok(Err(error)) = capture.as_mut().map(write) {
        crate::app::journal::event(
            "ERROR",
            "sim",
            format!("writing simulation recording: {error}"),
        );
        *capture = Err(error);
    }
}

pub(super) struct Telemetry {
    receiver: Decoder,
    last_time_us: u64,
    wire_buf: Vec<u8>,
    snapshots: crate::sim_events::SnapshotEncoder,
}

impl Telemetry {
    pub fn new() -> Self {
        Self {
            receiver: Decoder::default(),
            last_time_us: 0,
            wire_buf: Vec::with_capacity(4096),
            snapshots: crate::sim_events::SnapshotEncoder::default(),
        }
    }

    pub fn receive(
        &mut self,
        kind: u8,
        body: &[u8],
        status: &Mutex<SimStatus>,
        capture: &mut io::Result<Capture>,
    ) {
        match kind {
            MSG_OZLOG => {
                self.receiver.push(body);
                for packet in self.receiver.by_ref() {
                    if matches!(packet.kind(), "MOTOR" | "BATTERY") {
                        if let Ok(mut st) = status.lock() {
                            st.hardware.receive(&packet);
                        }
                    }
                    record(capture, |cap| cap.file.append(packet.bytes()));
                }
                if let Ok(cap) = capture.as_mut() {
                    cap.file.set_rejected(self.receiver.corrupt() as u64);
                }
            }
            ozton_simulator::protocol::MSG_STATS => {
                if let Some(stats) = ozton_simulator::protocol::decode_stats(body) {
                    record(capture, |cap| {
                        crate::sim_events::encode_hardware(&mut self.wire_buf, &stats)?;
                        cap.file.append(&self.wire_buf)
                    });
                    if let Ok(mut st) = status.lock() {
                        st.stats = Some(std::sync::Arc::new(stats));
                    }
                }
            }
            MSG_TRUTH => {
                if let Some(snap) = TruthSnapshot::decode(body) {
                    self.last_time_us = snap.time_us;
                    if let Ok(mut st) = status.lock() {
                        st.time_s = snap.time_us as f64 * 1e-6;
                        st.colliding = snap.colliding;
                        st.comp_status = snap.comp_status;
                        st.received = true;
                    }
                    record(capture, |cap| {
                        self.snapshots.encode(&mut self.wire_buf, &snap)?;
                        cap.file.append(&self.wire_buf)
                    });
                }
            }
            MSG_PIECES => {
                record(capture, |cap| {
                    crate::sim_events::encode_chunked_frame(
                        &mut self.wire_buf,
                        crate::sim_events::FIELD_OBJECTS,
                        self.last_time_us,
                        body,
                    )?;
                    cap.file.append(&self.wire_buf)
                });
            }
            MSG_JOINTS => {
                record(capture, |cap| {
                    crate::sim_events::encode_joints_frame(
                        &mut self.wire_buf,
                        self.last_time_us,
                        &decode_joints(body),
                    )?;
                    cap.file.append(&self.wire_buf)
                });
            }
            MSG_BODIES => {
                record(capture, |cap| {
                    crate::sim_events::encode_chunked_frame(
                        &mut self.wire_buf,
                        crate::sim_events::BODY_POSES,
                        self.last_time_us,
                        body,
                    )?;
                    cap.file.append(&self.wire_buf)
                });
            }
            MSG_DISPLAY => {
                record(capture, |cap| {
                    crate::sim_events::encode_display_frames(
                        &mut self.wire_buf,
                        self.last_time_us,
                        body,
                    )?;
                    cap.file.append(&self.wire_buf)
                });
            }
            MSG_SCORE => {
                record(capture, |cap| {
                    if let Some(decoded) = decode_score(body) {
                        crate::sim_events::encode_score_frame(
                            &mut self.wire_buf,
                            self.last_time_us,
                            &decoded,
                        )?;
                        cap.file.append(&self.wire_buf)?;
                    }
                    Ok(())
                });
            }
            _ => {}
        }
    }
}
