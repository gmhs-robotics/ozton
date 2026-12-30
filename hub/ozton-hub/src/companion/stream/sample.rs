use std::sync::Arc;

use ozton_simulation_runner::batch::jobs;
use ozton_simulator::protocol::LiveScene;
use serde_json::json;

use crate::companion::{
    http::Connection,
    robot::{Rendered, RobotView, ViewRequest},
    FieldSnapshot,
};

pub(super) struct Sample {
    pub(super) model: RobotView,
    pub(super) live: Option<Arc<LiveScene>>,
    pub(super) recording: Option<Arc<crate::log::Session>>,
    pub(super) frame: FieldSnapshot,
}

pub(super) fn sample(state: &Connection, revision: u64, view: &ViewRequest) -> Option<Sample> {
    let data = state.data.lock().ok()?;
    let model = data
        .robot
        .as_ref()
        .filter(|v| v.revision == revision)?
        .clone();
    let (live, recording, mut frame) = if let Some(id) = view.session {
        let session = data.sessions.iter().find(|s| s.id == id)?;
        (
            session.viewport.as_ref().and_then(|v| v.sample()),
            session.recording.clone(),
            session.frame?,
        )
    } else {
        let root = data.runs_dir.as_ref()?.parent()?.to_owned();
        drop(data);
        (
            Some(jobs::watch(&root, view.job.as_deref()?, view.worker?)?),
            None,
            FieldSnapshot {
                seconds: 0.,
                duration: 0.,
                pose: None,
                source: Some("Simulation"),
            },
        )
    };
    if let Some(scene) = &live {
        let t = scene.truth;
        frame.seconds = t.time_us as f64 * 1e-6;
        frame.pose = Some([t.x_m as f32, t.y_m as f32, t.heading_rad as f32]);
    }
    Some(Sample {
        model,
        live,
        recording,
        frame,
    })
}

impl Sample {
    pub(super) fn encode(
        self,
        camera: ViewRequest,
        sequence: u64,
        stream: String,
    ) -> Option<Vec<u8>> {
        let frame = self.frame;
        let recording = self.recording.as_deref().map(|s| (s, frame.seconds));
        // Keep high-resolution stills for picking. Live views have a smaller network budget.
        const LIVE_SIZE: u32 = 512;
        let Rendered::Frame { projection, jpeg } = camera
            .render(self.model, self.live, recording, LIVE_SIZE)
            .ok()?
        else {
            return None;
        };
        let info = serde_json::to_vec(&json!({
            "projection": projection, "frame": frame, "sequence": sequence, "stream": stream,
        }))
        .ok()?;
        Some(super::packet(&info, &jpeg))
    }
}
