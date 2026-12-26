use std::path::PathBuf;

use emath::{pos2, vec2, Rect};
use serde_json::{json, Value};

use crate::{
    desktop_replay::Replay,
    render3d::{Camera3D, Projection, Vec3},
};

#[derive(Clone, Copy, PartialEq)]
pub(in crate::desktop_tasks) enum View {
    Overview,
    Top,
    Viewport,
}

pub(crate) struct Settings {
    pub(in crate::desktop_tasks) duration: f64,
    pub(in crate::desktop_tasks) sessions: usize,
    pub(in crate::desktop_tasks) trimmed: bool,
    pub(in crate::desktop_tasks) start: String,
    pub(in crate::desktop_tasks) end: String,
    pub(in crate::desktop_tasks) fps: usize,
    pub(in crate::desktop_tasks) size: usize,
    pub(in crate::desktop_tasks) cycles: bool,
    pub(in crate::desktop_tasks) follow: bool,
    pub(in crate::desktop_tasks) view: View,
    pub(in crate::desktop_tasks) blender: PathBuf,
    viewport: [Camera3D; 3],
}

impl Settings {
    pub(in crate::desktop_tasks) fn new(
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
            follow: false,
            view: View::Overview,
            blender: default_blender(),
            viewport: [16. / 9., 16. / 9., 9. / 16.]
                .map(|aspect| replay.build_camera(frame(aspect), target, 1., true)),
        }
    }

    pub(in crate::desktop_tasks) fn range(&self) -> Result<[f64; 2], String> {
        let [start, end] = if self.trimmed {
            [
                self.start.trim().parse().unwrap_or(f64::NAN),
                self.end.trim().parse().unwrap_or(f64::NAN),
            ]
        } else {
            [0., self.duration]
        };
        if !(0. <= start && start < end && end <= self.duration) {
            return Err(format!(
                "Enter a start and end between 0 and {} s",
                self.duration
            ));
        }
        if ((end - start) * self.fps as f64).ceil() >= 1_048_574. {
            return Err(
                "This range exceeds Blender’s frame limit at the selected frame rate".into(),
            );
        }
        Ok([start, end])
    }

    pub(in crate::desktop_tasks) fn render(&self) -> Value {
        let [width, height] = [[1920, 1080], [3840, 2160], [1080, 1920]][self.size];
        json!({"width": width, "height": height, "fps": self.fps, "cycles": self.cycles})
    }

    pub(in crate::desktop_tasks) fn camera(&self) -> Value {
        let aspect = if self.size == 2 { 9. / 16. } else { 16. / 9. };
        let camera = match self.view {
            View::Viewport => self.viewport[self.size],
            View::Overview | View::Top => {
                let mut replay = Replay::default();
                replay.field_overview();
                if self.view == View::Top {
                    replay.top = true;
                    replay.orthographic = true;
                }
                replay.build_camera(
                    frame(aspect),
                    Vec3::ZERO,
                    if self.follow { 0.48 } else { 1. },
                    true,
                )
            }
        };
        json!({
            "eye": camera.position.to_array(),
            "target": camera.target.to_array(),
            "up": camera.up.to_array(),
            "shift": [-camera.lens_shift.x * aspect / 2., -camera.lens_shift.y / 2.],
            "fovy": camera.fovy,
            "orthographic": matches!(camera.projection, Projection::Orthographics),
            "follow": self.follow,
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
