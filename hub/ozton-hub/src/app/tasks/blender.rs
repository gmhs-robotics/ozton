//! Assemble a native Blender scene in a background recording job.
mod cli;
mod display;
mod finish;
mod mesh;
mod motion;
mod sample;
mod settings;
mod timeline;
mod tracks;

use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
    sync::Arc,
};

use serde_json::json;
use settings::Settings;
use tempfile::{tempdir, NamedTempFile};

use crate::{
    log::Session,
    render3d::{capture_geometry, MeshDraw},
    scene,
    workspaces::field::{Tab, Telemetry},
};

pub(crate) struct Export {
    settings: Settings,
    sessions: Vec<Arc<Session>>,
    duration: f64,
    cfg: scene::Config,
    assets: Arc<crate::models::Assets>,
    layout: scene::FieldLayout,
    field: Vec<MeshDraw>,
    robot: Option<Arc<crate::models::RobotModel>>,
}

impl Export {
    pub fn snapshot(tab: &Tab, world: crate::render3d::World) -> Result<Self, crate::HubError> {
        let data = tab
            .telemetry()
            .ok_or("Open a recording or simulation first")?;
        let target = camera_target(tab, &data);
        let sessions = match &tab.source {
            crate::workspaces::field::Source::Replay { run, .. } => run.sessions.clone(),
            _ => vec![data.session.ok_or("No recording available yet")?],
        };
        let duration: f64 = sessions.iter().map(|session| session.duration).sum();
        if !duration.is_finite() || duration <= 0. {
            return Err("The recording has no duration".into());
        }
        if (duration * settings::FPS as f64).ceil() >= 1_048_574. {
            return Err("This recording exceeds Blender’s frame limit at 60 fps".into());
        }
        let geometry = &tab.geometry;
        if geometry.robot_loading() {
            return Err("Wait for the scene geometry to finish loading".into());
        }
        let cfg = &geometry.cfg;
        let layout = tab.replay.field_layout(data.layout);
        let assets = geometry
            .assets
            .clone()
            .ok_or("Wait for the field geometry to finish loading")?;
        let field = capture_geometry(|| {
            if layout == scene::FieldLayout::Empty {
                assets.draw_field(layout);
            } else {
                assets.draw_field_dynamic(&[]);
            }
            scene::draw_obstacles(cfg);
        });
        Ok(Self {
            settings: Settings::new(&tab.replay, target, world),
            sessions,
            duration,
            cfg: cfg.clone(),
            field,
            assets,
            layout,
            robot: geometry.shared_robot(),
        })
    }

    pub(super) fn save(self, path: &Path) -> Result<String, crate::HubError> {
        let movie = cli::movie_path(path)?;
        let profile = self.write_scene(
            path,
            movie
                .file_name()
                .and_then(|s| s.to_str())
                .ok_or("Choose a UTF-8 filename")?,
        )?;
        cli::render(&self.settings.blender, path)
            .map_err(|err| format!("Saved {} but could not open Blender ({err}). Open the file and choose Render Animation.", path.display()))?;
        Ok(format!(
            "Launching Blender to render {} · {profile}",
            movie.display()
        ))
    }

    fn write_scene(&self, path: &Path, movie: &str) -> Result<String, crate::HubError> {
        let range = [0., self.duration];
        let motion = motion::Motion::recording(&self.sessions, self.cfg.clockwise_heading, range)?;
        let staging = tempdir()?;
        let folder = staging.path();
        let mut geometry = mesh::Geometry::default();
        let mut buffer = BufWriter::new(File::create(folder.join("geometry.bin"))?);
        let field = geometry.group(&self.field, &mut buffer)?;
        let tracks = self.sample(range, &mut geometry, &mut buffer, folder)?;
        buffer.flush()?;
        let size = ozton_scene::texture::WEAR_SIZE;
        image::save_buffer(
            folder.join("tyre-wear.png"),
            &ozton_scene::FIELD_WEAR[..size * size],
            size as u32,
            size as u32,
            image::ColorType::L8,
        )
        .map_err(|err| format!("Could not write field wear: {err}"))?;
        let manifest = json!({
            "wear_span": ozton_scene::texture::WEAR_SPAN_M,
            "meshes": geometry.meshes,
            "finishes": geometry.finishes,
            "stage": finish::Material::stage()?,
            "field": field,
            "tracks": tracks,
            "field_size": [self.cfg.width_m,self.cfg.length_m],
            "robot_name": if self.robot.is_some() { "Robot CAD" } else { "Robot footprint" },
            "motion": motion,
            "duration": self.duration,
            "render": self.settings.render(movie),
            "camera": self.settings.camera(),
        });
        let data = File::create(folder.join("scene.json"))?;
        let mut data = BufWriter::new(data);
        serde_json::to_writer(&mut data, &manifest)?;
        data.flush()?;
        cli::build(&self.settings.blender, folder)?;
        let profile = std::fs::read_to_string(folder.join("cycles.txt"))?;
        let generated = folder.join("scene.blend");
        let mut blend =
            File::open(generated).map_err(|e| format!("Blender produced no scene file ({e})"))?;
        let mut file = NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
        io::copy(&mut blend, file.as_file_mut())?;
        file.as_file().sync_all()?;
        file.persist_noclobber(path).map_err(|e| {
            if e.error.kind() == io::ErrorKind::AlreadyExists {
                "Choose a new filename to keep the existing file".to_string()
            } else {
                e.error.to_string()
            }
        })?;
        Ok(profile)
    }
}

fn camera_target(tab: &Tab, data: &Telemetry) -> crate::render3d::Vec3 {
    let replay = &tab.replay;
    let robot = replay
        .follow
        .then(|| {
            let frame = data
                .scene_session(replay.follow_live)
                .map(|session| ozton_scene::replay::Frame::at(session, replay.t));
            let truth = data
                .sample_viewport(replay)
                .map(|live| scene::TruthPose3D::from(live.truth))
                .or_else(|| frame?.truth().map(|truth| truth.pose));
            if let Some(pose) = truth {
                return Some(scene::ground(pose.x, pose.y, pose.z));
            }
            frame
                .and_then(|frame| frame.estimate())
                .map(|pose| scene::ground(pose.x, pose.y, 0.))
                .or_else(|| data.fallback_pose.map(|[x, y, _]| scene::ground(x, y, 0.)))
        })
        .flatten();
    replay.field_camera_target(robot)
}
