//! A self-contained glTF animation using the same unculled geometry as the viewport.
mod glb;
mod mesh;
mod motion;
#[cfg(test)]
mod tests;

use std::{path::Path, sync::Arc};

use tempfile::NamedTempFile;

use super::Job;
use crate::{
    desktop_field::Tab,
    log::Session,
    render3d::{capture_geometry, MeshDraw},
    scene, App,
};

pub(super) struct Export {
    session: Arc<Session>,
    clockwise: bool,
    field: Vec<MeshDraw>,
    robot: Vec<MeshDraw>,
    cad: bool,
}

impl Export {
    fn snapshot(tab: &Tab) -> Result<Self, String> {
        // Use the selected session's history, never the live interpolation buffer.
        let data = tab
            .telemetry()
            .ok_or("Open a recording or simulation first")?;
        let session = data.session.ok_or("No route recorded yet")?;
        let geometry = &tab.geometry;
        if geometry.robot_loading() {
            return Err("Wait for the project CAD to finish loading".into());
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
            session,
            clockwise: cfg.clockwise_heading,
            field,
            robot,
            cad: model.is_some(),
        })
    }

    pub(super) fn save(self, path: &Path) -> Result<String, String> {
        let motion = motion::Motion::read(&self.session, self.clockwise)?;
        let mut doc = glb::Document::default();
        let robot = doc.group(
            if self.cad {
                "Robot CAD"
            } else {
                "Robot footprint"
            },
            &self.robot,
        )?;
        let mut roots = vec![robot];
        if !self.field.is_empty() {
            roots.push(doc.group("Field", &self.field)?);
        }
        if let Some(trail) = motion.trail() {
            roots.push(doc.group("Traveled route", &[trail])?);
        }
        let animation = motion.animation(&mut doc, robot);
        let mut file = NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))
            .map_err(|e| e.to_string())?;
        doc.write(roots, animation, file.as_file_mut())?;
        file.as_file().sync_all().map_err(|e| e.to_string())?;
        // A project may already contain meshes.glb or field.glb. Never replace either.
        file.persist_noclobber(path).map_err(|e| {
            if e.error.kind() == std::io::ErrorKind::AlreadyExists {
                "Choose a new filename to keep the existing file".to_string()
            } else {
                e.error.to_string()
            }
        })?;
        let model = if self.cad { "CAD" } else { "footprint" };
        let field = if self.field.is_empty() {
            "without field"
        } else {
            "with field"
        };
        Ok(format!(
            "Exported {} ({model} {field}) to {}",
            motion.source,
            path.display()
        ))
    }
}

impl App {
    pub(crate) fn export_blender(&mut self, id: u64) {
        if self.recordings.busy() {
            self.fail("Wait for the current recording task to finish");
            return;
        }
        let Some(tab) = self.field.tabs.iter().find(|tab| tab.id == id) else {
            return;
        };
        let export = match Export::snapshot(tab) {
            Ok(export) => export,
            Err(error) => return self.fail(error),
        };
        let Some(mut path) = rfd::FileDialog::new()
            .set_title("Export to Blender")
            .set_file_name("route.glb")
            .add_filter("Binary glTF", &["glb"])
            .save_file()
        else {
            return;
        };
        if path.extension().is_none() {
            path.set_extension("glb");
        }
        if !path
            .extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("glb"))
        {
            self.fail("Choose a filename ending in .glb");
            return;
        }
        self.recordings.start(Job::Blender(export, path));
    }
}
