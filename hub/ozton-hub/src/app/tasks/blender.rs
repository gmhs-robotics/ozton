//! Assemble a native Blender scene in a background recording job.
mod cli;
mod display;
mod finish;
mod mesh;
mod motion;
mod sample;
pub(crate) mod settings;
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
    pub settings: Settings,
    sessions: Vec<Arc<Session>>,
    cfg: scene::Config,
    assets: Arc<crate::models::Assets>,
    layout: scene::FieldLayout,
    field: Vec<MeshDraw>,
    robot: Option<Arc<crate::models::RobotModel>>,
}

impl Export {
    pub fn snapshot(tab: &Tab) -> Result<Self, crate::HubError> {
        let data = tab
            .telemetry()
            .ok_or("Open a recording or simulation first")?;
        let target = camera_target(tab, &data);
        let sessions = match &tab.source {
            crate::workspaces::field::Source::Replay { run, .. } => run.sessions.clone(),
            _ => vec![data.session.ok_or("No recording available yet")?],
        };
        let duration = sessions.iter().map(|session| session.duration).sum();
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
            settings: Settings::new(&tab.replay, target, duration, sessions.len()),
            sessions,
            cfg: cfg.clone(),
            field,
            assets,
            layout,
            robot: geometry.shared_robot(),
        })
    }

    pub(super) fn save(self, path: &Path) -> Result<String, crate::HubError> {
        let profile = self.write_scene(path)?;
        Ok(format!(
            "Exported Blender scene to {}{profile}",
            path.display()
        ))
    }

    fn write_scene(&self, path: &Path) -> Result<String, crate::HubError> {
        if path.exists() {
            return Err("Choose a new filename to keep the existing file".into());
        }
        let range = self.settings.range()?;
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
            "duration": range[1] - range[0],
            "render": self.settings.render(),
            "camera": self.settings.camera(),
        });
        let data = File::create(folder.join("scene.json"))?;
        let mut data = BufWriter::new(data);
        serde_json::to_writer(&mut data, &manifest)?;
        data.flush()?;
        cli::build(&self.settings.blender, folder)?;
        let profile = if self.settings.cycles {
            let detail = std::fs::read_to_string(folder.join("cycles.txt"))?;
            format!(" · Cycles {detail}")
        } else {
            String::new()
        };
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
