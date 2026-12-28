use std::path::PathBuf;

use emath::{pos2, vec2, Rect};
use serde_json::{json, Value};

use crate::{
    render3d::{Camera3D, Projection, Vec3, World},
    replay::Replay,
};

pub(super) const FPS: usize = 60;
const ASPECT: f32 = 16. / 9.;

pub(super) struct Settings {
    pub blender: PathBuf,
    lighting: World,
    viewport: Camera3D,
}

impl Settings {
    pub fn new(replay: &Replay, target: Vec3, world: World) -> Self {
        let frame = Rect::from_min_size(pos2(0., 0.), vec2(100. * ASPECT, 100.));
        Self {
            blender: default_blender(),
            lighting: match world {
                World::Flat => World::Studio,
                world => world,
            },
            viewport: replay.build_camera(frame, target, 1., true),
        }
    }

    pub fn render(&self, movie: &str) -> Value {
        json!({
            "fps": FPS, "movie": movie,
            "lighting": self.lighting, "rig": self.lighting.rig(),
        })
    }

    pub fn camera(&self) -> Value {
        let camera = self.viewport;
        json!({
            "eye": camera.position.to_array(),
            "target": camera.target.to_array(),
            "up": camera.up.to_array(),
            "shift": [-camera.lens_shift.x * ASPECT / 2., -camera.lens_shift.y / 2.],
            "fovy": camera.fovy,
            "orthographic": matches!(camera.projection, Projection::Orthographics),
        })
    }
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
