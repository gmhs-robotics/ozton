//! Shared CAD assets and per-session field geometry.
use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    rc::{Rc, Weak},
};

use ozton_analysis::project::{Cad, Config, Project};
use ozton_sim_core::{CadModelSpec, SimRobotSpec};

use crate::{desktop_feedback::Feedback, log, models};

pub(crate) fn matches_sim_model(root: &Path, visual: &Cad, sim: &CadModelSpec) -> bool {
    root.join(&visual.path) == root.join(&sim.glb_path)
        && visual.metres_per_unit == sim.metres_per_unit
        && visual.rotation_xyzw == sim.rotation_xyzw
        && visual.translation_right_forward_up_m == sim.translation_m
}

pub(crate) fn visual_model_uses_sim(
    root: &Path,
    project: Option<&Project>,
    spec: &SimRobotSpec,
) -> bool {
    project
        .and_then(|project| project.cad.as_ref())
        .is_none_or(|visual| {
            spec.cad
                .as_ref()
                .is_some_and(|sim| matches_sim_model(root, visual, sim))
        })
}

#[derive(Default)]
pub(crate) struct Geometry {
    key: String,
    pub cfg: Config,
    pub assets: Option<Rc<models::Assets>>,
    pub robot: Option<Rc<models::RobotModel>>,
}

#[derive(Default)]
pub(crate) struct Cache {
    fields: HashMap<String, Weak<models::Assets>>,
    robots: HashMap<String, Weak<models::RobotModel>>,
}

impl Cache {
    pub fn prune(&mut self) {
        self.fields.retain(|_, asset| asset.strong_count() > 0);
        self.robots.retain(|_, asset| asset.strong_count() > 0);
    }

    pub fn prepare_camera_field(&mut self, geometry: &mut Geometry, feedback: &mut Feedback) {
        if geometry.key.is_empty() {
            let map = crate::field_map::field_map();
            geometry.key = format!("{}/{}", map.identity.id, map.identity.revision);
            let span = 2.0 * map.gps.inner_wall_m;
            geometry.cfg = Config {
                width_m: span,
                length_m: span,
                ..Config::default()
            };
            geometry.assets = self.field(&geometry.cfg, None, feedback);
        }
    }

    fn field(
        &mut self,
        cfg: &Config,
        directory: Option<&Path>,
        feedback: &mut Feedback,
    ) -> Option<Rc<models::Assets>> {
        let key = format!(
            "{directory:?}|{}|{}|{}|{}",
            cfg.width_m, cfg.length_m, cfg.override_goals, cfg.initial_objects
        );
        cached(&mut self.fields, key, || {
            load_field(cfg, directory, feedback)
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn prepare(
        &mut self,
        geometry: &mut Geometry,
        root: &Path,
        project: Option<&Project>,
        spec: Option<&SimRobotSpec>,
        spec_revision: u64,
        replay_joints: bool,
        recording: Option<(usize, &log::Session)>,
        feedback: &mut Feedback,
    ) {
        let scene = project.map(|p| &p.scene);
        let cad = project.and_then(|p| p.cad.as_ref());
        let key = format!(
            "{root:?}|{scene:?}|{cad:?}|{spec_revision}|{replay_joints}|{}|{:?}",
            spec.is_some(),
            recording.map(|(index, _)| index),
        );
        if geometry.key == key {
            return;
        }
        geometry.key = key;
        let cfg = scene.cloned().unwrap_or_default();
        let dir = cfg
            .asset_dir
            .as_ref()
            .map(|p| root.join(p))
            .or_else(|| std::env::var_os("OZTON_HUB_ASSETS").map(PathBuf::from));
        geometry.assets = self.field(&cfg, dir.as_deref(), feedback);

        let sim_path = spec
            .and_then(|s| s.cad.as_ref())
            .map(|cad| root.join(&cad.glb_path))
            .filter(|path| path.is_file());
        let robot_key = format!(
            "{root:?}|{spec_revision}|{sim_path:?}|{cad:?}|{replay_joints}|{}|{}",
            cfg.robot_center_right_m, cfg.robot_center_forward_m,
        );
        geometry.robot = cached(&mut self.robots, robot_key, || {
            let loaded = match (spec, sim_path) {
                (Some(spec), Some(path)) => {
                    let replay_cad = cad.filter(|_| replay_joints);
                    models::RobotModel::load_sim(spec, &path, replay_cad)
                }
                _ => cad.map(|cad| models::RobotModel::load(cad, &cfg, root))?,
            };
            loaded
                .map_err(|error| feedback.error(format!("Could not load robot GLB: {error}")))
                .ok()
        });
        geometry.cfg = cfg;
    }
}

fn cached<T>(
    items: &mut HashMap<String, Weak<T>>,
    key: String,
    load: impl FnOnce() -> Option<T>,
) -> Option<Rc<T>> {
    if let Some(value) = items.get(&key).and_then(Weak::upgrade) {
        return Some(value);
    }
    let value = Rc::new(load()?);
    items.insert(key, Rc::downgrade(&value));
    Some(value)
}

fn load_field(
    cfg: &Config,
    directory: Option<&Path>,
    feedback: &mut Feedback,
) -> Option<models::Assets> {
    if ![cfg.width_m, cfg.length_m]
        .iter()
        .all(|size| size.is_finite() && *size > 0.0)
    {
        feedback.error("CAD field dimensions must be positive and finite".into());
        return None;
    }
    if let Some(directory) = directory {
        match models::Assets::load(
            directory,
            cfg.width_m,
            cfg.length_m,
            cfg.override_goals,
            cfg.initial_objects,
        ) {
            Ok(assets) => return Some(assets),
            Err(error) => feedback.error(format!("Using the bundled CAD field. {error}")),
        }
    }
    models::Assets::bundled(cfg.width_m, cfg.length_m, cfg.override_goals)
        .map_err(|error| feedback.error(format!("Could not load the bundled CAD field. {error}")))
        .ok()
}
