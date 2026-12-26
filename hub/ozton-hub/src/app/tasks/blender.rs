//! Assemble a native Blender scene in a background recording job.
mod mesh;
mod motion;
pub(crate) mod settings;
#[cfg(test)]
mod tests;

use std::{
    fs::{self, File},
    io::{self, BufWriter, Write},
    path::Path,
    process::Command,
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
    clockwise: bool,
    field: Vec<MeshDraw>,
    robot: Vec<MeshDraw>,
    cad: bool,
}

impl Export {
    pub fn snapshot(tab: &Tab) -> Result<Self, String> {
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
        if geometry.robot_loading() || geometry.assets.is_none() {
            return Err("Wait for the scene geometry to finish loading".into());
        }
        let cfg = &geometry.cfg;
        let layout = tab.replay.field_layout(data.layout);
        let field = capture_geometry(|| {
            if let Some(assets) = &geometry.assets {
                scene::draw_field(cfg, assets, layout);
            }
        });
        let model = geometry.robot();
        let robot = capture_geometry(|| scene::draw_live_robot([0.; 3], cfg, model));
        Ok(Self {
            settings: Settings::new(&tab.replay, target, duration, sessions.len()),
            sessions,
            clockwise: cfg.clockwise_heading,
            field,
            robot,
            cad: model.is_some(),
        })
    }

    pub(super) fn save(self, path: &Path) -> Result<String, String> {
        self.write_scene(path)?;
        Ok(format!("Exported Blender scene to {}", path.display()))
    }

    fn write_scene(&self, path: &Path) -> Result<(), String> {
        if path.exists() {
            return Err("Choose a new filename to keep the existing file".into());
        }
        let range = self.settings.range()?;
        let motion = motion::Motion::recording(&self.sessions, self.clockwise, range)?;
        let staging = tempdir().map_err(|e| e.to_string())?;
        let folder = staging.path();
        let mut geometry = mesh::Geometry::default();
        let mut buffer =
            BufWriter::new(File::create(folder.join("geometry.bin")).map_err(|e| e.to_string())?);
        let field = geometry.group(&self.field, &mut buffer)?;
        let robot = geometry.group(&self.robot, &mut buffer)?;
        if robot.is_empty() {
            return Err("No robot geometry is available".into());
        }
        buffer.flush().map_err(|e| e.to_string())?;
        let manifest = json!({
            "meshes": geometry.meshes,
            "finishes": geometry.finishes,
            "field": field,
            "robot": robot,
            "robot_name": if self.cad { "Robot CAD" } else { "Robot footprint" },
            "motion": motion,
            "duration": range[1] - range[0],
            "render": self.settings.render(),
            "camera": self.settings.camera(),
        });
        let data = File::create(folder.join("scene.json")).map_err(|e| e.to_string())?;
        let mut data = BufWriter::new(data);
        serde_json::to_writer(&mut data, &manifest).map_err(|e| e.to_string())?;
        data.flush().map_err(|e| e.to_string())?;
        let script = folder.join("build_scene.py");
        fs::write(&script, include_str!("blender/build_scene.py")).map_err(|e| e.to_string())?;
        let generated = folder.join("scene.blend");
        run_blender(&self.settings.blender, &script, folder)?;
        let mut blend =
            File::open(generated).map_err(|e| format!("Blender produced no scene file ({e})"))?;
        let mut file = NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))
            .map_err(|e| e.to_string())?;
        io::copy(&mut blend, file.as_file_mut()).map_err(|e| e.to_string())?;
        file.as_file().sync_all().map_err(|e| e.to_string())?;
        file.persist_noclobber(path).map_err(|e| {
            if e.error.kind() == io::ErrorKind::AlreadyExists {
                "Choose a new filename to keep the existing file".to_string()
            } else {
                e.error.to_string()
            }
        })?;
        Ok(())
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

fn run_blender(executable: &Path, script: &Path, folder: &Path) -> Result<(), String> {
    let output = Command::new(executable)
        .env("ALSOFT_DRIVERS", "null")
        .args([
            "--background",
            "-noaudio",
            "--factory-startup",
            "--disable-autoexec",
            "--python-exit-code",
            "1",
            "--python",
        ])
        .arg(script)
        .arg("--")
        .arg(folder)
        .output()
        .map_err(|error| {
            if error.kind() == io::ErrorKind::NotFound {
                "Install Blender 4.5 or later and choose its executable in Export".to_owned()
            } else {
                format!("Could not start Blender ({error})")
            }
        })?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        let detail = if stderr.trim().is_empty() {
            &stdout
        } else {
            &stderr
        };
        let lines: Vec<_> = detail
            .lines()
            .rev()
            .filter(|line| !line.trim().is_empty())
            .take(5)
            .collect();
        return Err(format!(
            "Blender export failed ({})\n{}",
            output.status,
            lines.into_iter().rev().collect::<Vec<_>>().join("\n")
        ));
    }
    Ok(())
}
