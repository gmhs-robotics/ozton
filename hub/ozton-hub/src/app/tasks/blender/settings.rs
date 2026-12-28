use std::path::PathBuf;

use emath::{pos2, vec2, Rect};
use serde_json::{json, Value};

use crate::{
    render3d::{Camera3D, Projection, Vec3, World},
    replay::Replay,
};

#[derive(Clone, Copy, PartialEq, serde::Serialize)]
pub(in crate::app::tasks) enum View {
    Director,
    Follow,
    Scoring,
    Overview,
    Top,
    Viewport,
}

pub(crate) struct Settings {
    pub(in crate::app::tasks) duration: f64,
    pub(in crate::app::tasks) sessions: usize,
    pub(in crate::app::tasks) trimmed: bool,
    pub(in crate::app::tasks) start: String,
    pub(in crate::app::tasks) end: String,
    pub(in crate::app::tasks) fps: usize,
    pub(in crate::app::tasks) size: usize,
    pub(in crate::app::tasks) cycles: bool,
    pub(in crate::app::tasks) samples: usize,
    pub(in crate::app::tasks) lighting: World,
    pub(in crate::app::tasks) output: usize,
    pub(in crate::app::tasks) motion_blur: bool,
    pub(in crate::app::tasks) focus: bool,
    pub(in crate::app::tasks) framing: usize,
    pub(in crate::app::tasks) exposure: i8,
    pub(in crate::app::tasks) view: View,
    pub(in crate::app::tasks) blender: PathBuf,
    viewport: [Camera3D; 3],
}

impl Settings {
    pub(in crate::app::tasks) fn new(
        replay: &Replay,
        target: Vec3,
        duration: f64,
        sessions: usize,
    ) -> Self {
        Self {
            duration,
            sessions,
            trimmed: false,
            start: "0".into(),
            end: duration.to_string(),
            fps: 60,
            size: 0,
            cycles: true,
            samples: 192,
            lighting: World::default(),
            output: 0,
            motion_blur: true,
            focus: true,
            framing: 1,
            exposure: 0,
            view: View::Director,
            blender: default_blender(),
            viewport: [16. / 9., 16. / 9., 9. / 16.]
                .map(|aspect| replay.build_camera(frame(aspect), target, 1., true)),
        }
    }

    pub(in crate::app::tasks) fn range(&self) -> Result<[f64; 2], crate::HubError> {
        let [start, end] = if self.trimmed {
            [
                self.start.trim().parse().unwrap_or(f64::NAN),
                self.end.trim().parse().unwrap_or(f64::NAN),
            ]
        } else {
            [0., self.duration]
        };
        if !(0. <= start && start < end && end <= self.duration) {
            return Err(format!("Enter a start and end between 0 and {} s", self.duration).into());
        }
        if ((end - start) * self.fps as f64).ceil() >= 1_048_574. {
            return Err(
                "This range exceeds Blender’s frame limit at the selected frame rate".into(),
            );
        }
        Ok([start, end])
    }

    pub(in crate::app::tasks) fn render(&self) -> Value {
        let [width, height] = [[1920, 1080], [3840, 2160], [1080, 1920]][self.size];
        json!({
            "width": width, "height": height, "fps": self.fps,
            "cycles": self.cycles, "samples": self.samples,
            "lighting": self.lighting, "rig": self.lighting.rig(),
            "output": (["PNG", "OPEN_EXR", "FFMPEG"][self.output]),
            "motion_blur": self.motion_blur, "exposure": self.exposure,
        })
    }

    pub(in crate::app::tasks) fn camera(&self) -> Value {
        let aspect = if self.size == 2 { 9. / 16. } else { 16. / 9. };
        let camera = self.viewport[self.size];
        json!({
            "eye": camera.position.to_array(),
            "target": camera.target.to_array(),
            "up": camera.up.to_array(),
            "shift": [-camera.lens_shift.x * aspect / 2., -camera.lens_shift.y / 2.],
            "fovy": camera.fovy,
            "orthographic": matches!(camera.projection, Projection::Orthographics),
            "mode": self.view, "focus": self.focus,
            "framing": ([0.75, 1.0, 1.4][self.framing]),
        })
    }
}

fn frame(aspect: f32) -> Rect {
    Rect::from_min_size(pos2(0., 0.), vec2(100. * aspect, 100.))
}

fn default_blender() -> PathBuf {
    if let Some(path) = std::env::var_os("OZTON_BLENDER").filter(|p| !p.is_empty()) {
        return path.into();
    }
    let mac = PathBuf::from("/Applications/Blender.app/Contents/MacOS/Blender");
    if cfg!(target_os = "macos") && mac.is_file() {
        return mac;
    }
    PathBuf::from(if cfg!(windows) {
        "blender.exe"
    } else {
        "blender"
    })
}
