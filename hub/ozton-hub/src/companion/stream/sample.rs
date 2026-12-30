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
                entity: 0,
                policy: Default::default(),
                clockwise: false,
                layout: crate::scene::FieldLayout::Match,
                seconds: 0.,
                duration: 0.,
                pose: None,
                source: Some("Simulation"),
            },
        )
    };
    if let Some(scene) = &live {
        let query = ozton_scene::resolution::Query {
            latest: Some(scene),
            ..Default::default()
        };
        frame.seconds = query.time();
        let p = query.truth().ok()?.value.pose;
        frame.pose = Some([p.x, p.y, p.heading]);
    }
    Some(Sample {
        model,
        live,
        recording,
        frame,
    })
}

impl Sample {
    pub(super) fn jpeg(
        self,
        mut camera: ViewRequest,
        sequence: u64,
        stream: &str,
        wire: &mut super::wire::Wire,
    ) -> Option<Vec<u8>> {
        let frame = self.frame;
        camera.pose = frame.pose;
        let recording = Some((self.recording.as_deref(), frame));
        // Keep high-resolution stills for picking. Live views have a smaller network budget.
        const LIVE_SIZE: u32 = 512;
        let Rendered::Frame { projection, jpeg } = camera
            .render_frame(self.model, self.live, recording, LIVE_SIZE)
            .ok()?
        else {
            return None;
        };
        let info = serde_json::to_vec(&json!({
            "projection": projection, "frame": frame, "sequence": sequence, "stream": stream,
        }))
        .ok()?;
        wire.send(&info, &[&jpeg]).ok()
    }
}
