use std::{
    io,
    path::Path,
    sync::{Arc, Mutex},
};

use ozton_analysis::recording::{SceneDecoder, SceneFrame, SimulationClock};
use ozton_log::Decoder;
use ozton_simulator::protocol::MSG_OZLOG;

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
    scene: SceneDecoder,
}

impl Telemetry {
    pub fn new() -> Self {
        Self {
            receiver: Decoder::default(),
            scene: SceneDecoder::default(),
        }
    }

    pub fn receive(
        &mut self,
        kind: u8,
        body: &[u8],
        status: &Mutex<SimStatus>,
        capture: &mut io::Result<Capture>,
    ) {
        if kind == MSG_OZLOG {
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
            return;
        }
        let group = match self.scene.receive(kind, body) {
            Ok(Some(group)) => group,
            Ok(None) => return,
            Err(error) => return record(capture, |_| Err(error)),
        };
        record(capture, |cap| cap.file.append(group.records));
        let Some(frame) = group.frame else { return };
        match frame {
            SceneFrame::Hardware(stats) => {
                if let Ok(mut st) = status.lock() {
                    st.stats = Some(Arc::new(stats));
                    st.stats_received_at = Some(std::time::Instant::now());
                }
            }
            SceneFrame::Truth(snap) => {
                if let Ok(mut st) = status.lock() {
                    st.time_s = snap.time_us as f64 * 1e-6;
                    st.colliding = snap.colliding;
                    st.comp_status = snap.comp_status;
                    st.received = true;
                }
            }
            _ => {}
        }
    }
}
