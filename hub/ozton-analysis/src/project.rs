//! Versioned, portable robot project and survey. SI units unless specified.
mod cad_joints {
    use std::collections::BTreeMap;

    use serde::{Deserialize, Serialize};

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(rename_all = "snake_case")]
    pub enum CadJointMotion {
        Translation,
        Rotation,
    }

    impl CadJointMotion {
        pub fn unit(self) -> &'static str {
            match self {
                Self::Translation => "m",
                Self::Rotation => "rad",
            }
        }
    }

    /// Rest geometry driven by a joint of the same name in the recording.
    #[derive(Clone, Debug, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    pub struct CadJoint {
        pub motion: CadJointMotion,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        pub onshape_occurrence: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pub gltf_node: Option<usize>,
        pub axis_right_forward_up: [f32; 3],
        #[serde(default)]
        pub origin_right_forward_up_m: [f32; 3],
        #[serde(default)]
        pub position_at_rest: f32,
    }

    pub(super) fn validate(
        joints: &BTreeMap<String, CadJoint>,
    ) -> Result<(), crate::AnalysisError> {
        let mut selectors = std::collections::BTreeSet::new();
        let mut uses_nodes = None;
        for (name, joint) in joints {
            let uses_node = joint.gltf_node.is_some();
            let axis_length_squared = joint
                .axis_right_forward_up
                .iter()
                .map(|v| v * v)
                .sum::<f32>();
            if name.trim().is_empty()
                || joint.onshape_occurrence.is_empty() != uses_node
                || joint
                    .onshape_occurrence
                    .iter()
                    .any(|id| id.trim().is_empty())
                || !axis_length_squared.is_finite()
                || axis_length_squared <= 1e-12
                || !joint
                    .origin_right_forward_up_m
                    .iter()
                    .all(|axis| axis.is_finite())
                || !joint.position_at_rest.is_finite()
            {
                return Err(format!(
                    "Invalid CAD joint {name}. Specify one selector and a finite axis and rest position."
                ).into());
            }
            if uses_nodes
                .replace(uses_node)
                .is_some_and(|previous| previous != uses_node)
            {
                return Err("Use the same CAD joint selector type throughout this model".into());
            }
            if !selectors.insert((joint.gltf_node, &joint.onshape_occurrence)) {
                return Err(format!("CAD joint {name} repeats a geometry selector").into());
            }
        }
        Ok(())
    }

    pub(super) fn validate_simulation(
        joints: &BTreeMap<String, CadJoint>,
    ) -> Result<(), crate::AnalysisError> {
        validate(joints)?;
        if joints.values().any(|joint| joint.gltf_node.is_some()) {
            return Err("Simulation replay joints require Onshape occurrence IDs".into());
        }
        Ok(())
    }
}
mod description {
    use ozton_robot::DeviceKind;

    use super::{Mount, Project};

    /// Converts the robot physical description into viewer geometry and mounts.
    pub fn apply_description(
        p: &mut Project,
        r: &ozton_robot::Robot,
    ) -> Result<(), crate::AnalysisError> {
        r.validate_model()?;
        let [w, l] = r.geometry.size();
        let [x, y] = r.geometry.center();
        if p.name.trim().is_empty() {
            p.name.clone_from(&r.name);
        }
        p.scene.robot_width_m = w as f32;
        p.scene.robot_length_m = l as f32;
        p.scene.robot_center_right_m = x as f32;
        p.scene.robot_center_forward_m = y as f32;
        if let Some(height) = r.geometry.height {
            p.scene.robot_height_m = height.metres() as f32;
        }
        p.geometry_measured = r.geometry.height.is_some();
        p.scene.clockwise_heading = false;
        p.scene.sensors.clear();

        let mut range_idx = 0usize;
        for dev in r.devices.values() {
            if dev.kind == DeviceKind::Distance {
                if let Some(mount) = dev.mount {
                    let [rx, fy, uz] = mount.rebased_xyz(r.geometry.tracking_origin);
                    p.scene.sensors.insert(
                        range_idx.to_string(),
                        Mount {
                            port: Some(dev.port),
                            right_m: rx as f32,
                            forward_m: fy as f32,
                            height_m: uz as f32,
                            bearing_deg: mount.yaw.degrees() as f32,
                        },
                    );
                    range_idx += 1;
                }
            }
        }
        p.scene.validate()?;
        Ok(())
    }

    #[test]
    fn robot_refresh_preserves_project_identity() {
        let mut project = Project::new("Competition".into());
        let robot = ozton_robot::Robot::draft("Atlas".into());
        apply_description(&mut project, &robot).unwrap();
        let mut reopened = project.clone();
        apply_description(&mut reopened, &robot).unwrap();
        assert_eq!(reopened.name, "Competition");
        reopened.name.clear();
        apply_description(&mut reopened, &robot).unwrap();
        assert_eq!(reopened.name, "Atlas");
    }
}
pub mod github {
    //! Import a GitHub checkout without executing the project's build or replacing local files.
    use std::{
        fs,
        path::{Path, PathBuf},
    };

    use crate::{
        deploy::{self, CancellationToken},
        AnalysisError,
    };

    struct Repository<'a> {
        owner: &'a str,
        name: &'a str,
    }

    fn parse(input: &str) -> Result<Repository<'_>, AnalysisError> {
        let input = input.trim().trim_end_matches('/');
        let slug = input.strip_prefix("https://github.com/").unwrap_or(input);
        let slug = slug.strip_suffix(".git").unwrap_or(slug);
        let invalid = "Enter owner/repository or an HTTPS GitHub repository URL.";
        let (owner, name) = slug.split_once('/').ok_or(invalid)?;
        if !owner.starts_with(|c: char| c.is_ascii_alphanumeric())
            || !owner
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || c == b'-')
            || name.is_empty()
            || name.ends_with('.')
            || !name
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || b"._-".contains(&c))
        {
            return Err(invalid.into());
        }
        Ok(Repository { owner, name })
    }

    pub struct Import {
        pub root: PathBuf,
        pub notes: Vec<String>,
    }

    pub fn clone_repository(
        input: &str,
        cancel: &CancellationToken,
    ) -> Result<Import, AnalysisError> {
        let repo = parse(input)?;
        let parent = std::env::home_dir()
            .ok_or("Cannot locate your home directory")?
            .join("Ozton")
            .join(repo.owner);
        clone_into(repo, &parent, deploy::host_command("git"), cancel)
    }

    fn clone_into(
        repo: Repository<'_>,
        parent: &Path,
        mut cmd: std::process::Command,
        cancel: &CancellationToken,
    ) -> Result<Import, AnalysisError> {
        fs::create_dir_all(parent)?;
        let folder = parent.join(repo.name);
        if folder.try_exists()? {
            return Err(format!(
                "{} already exists. Open the existing project or move the folder before cloning again.",
                folder.display()
            )
            .into());
        }
        let temp = tempfile::tempdir_in(parent)?;
        let checkout = temp.path().join(repo.name);
        cmd.current_dir(temp.path())
            .env("GIT_TERMINAL_PROMPT", "0")
            .args([
                "clone",
                "--quiet",
                "--",
                &format!("https://github.com/{}/{}.git", repo.owner, repo.name),
            ])
            .arg(&checkout);
        // Credential-helper diagnostics can contain private URLs. Never journal them.
        if !deploy::run_streaming(cmd, Some(cancel), |_, _| {})? {
            return Err("Clone failed. Check the repository name and network. Private repositories require GitHub access through your Git credential helper.".into());
        }
        for name in ["Cargo.toml", "robot.ozton", ".ozton"] {
            if checkout.join(name).is_symlink() {
                return Err(format!("Expected a regular project entry at {name}").into());
            }
        }
        super::load(&checkout)?;
        if cancel.is_cancelled() {
            return Err("Clone cancelled".into());
        }
        fs::rename(checkout, &folder)?;
        Ok(Import {
            root: folder,
            notes: Vec::new(),
        })
    }
}
mod recordings;
mod scene;
pub mod sdk {
    //! Resolve the distribution relative to the running executable, even after relocation.
    use std::path::{Path, PathBuf};

    pub fn installed_sdk() -> Option<PathBuf> {
        let exe = std::env::current_exe().ok()?;
        let root = exe.parent()?.parent()?.join("share/ozton-hub/sdk");
        root.join("Cargo.toml").is_file().then_some(root)
    }

    pub(super) fn checkout() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
    }
}
mod starter;
mod storage;

use std::collections::BTreeMap;

pub use cad_joints::{CadJoint, CadJointMotion};
pub use description::apply_description;
pub use recordings::{
    import, import_sd_runs, list_runs, project_revision, run_files, run_revision,
    simulation_directory, RunQuery, SdImport,
};
pub use scene::{Config, Mount, Obstacle};
pub use sdk::installed_sdk;
use serde::{Deserialize, Serialize};
pub use storage::{init, load, load_cad, manifest_for, read_scene, runs_dir, save_manifest};

/// Deployment choices saved with the robot project by the desktop Hub.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct FirmwareSettings {
    pub slot: Option<u8>,
    pub logging: Option<bool>,
    pub cold_upload: Option<bool>,
    pub features: Vec<String>,
}

impl FirmwareSettings {
    fn is_default(&self) -> bool {
        self == &Self::default()
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Project {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<ozton_robot::calibration::Calibration>,
    #[serde(default)]
    pub game: ozton_simulator::games::ProjectGame,
    pub schema_version: u32,
    pub name: String,
    #[serde(default, skip_serializing_if = "FirmwareSettings::is_default")]
    pub firmware: FirmwareSettings,
    pub scene: Config,
    #[serde(default)]
    pub geometry_measured: bool,
    /// Firmware replay bindings for the active simulation assembly.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub simulation_replay_joints: BTreeMap<String, CadJoint>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub robot_tags: Vec<RobotTag>,
}

impl Project {
    pub fn new(name: String) -> Self {
        let scene = Config {
            ..Config::default()
        };
        Self {
            game: Default::default(),
            schema_version: 1,
            name,
            firmware: FirmwareSettings::default(),
            scene,
            calibration: None,
            geometry_measured: false,
            simulation_replay_joints: BTreeMap::new(),
            robot_tags: Vec::new(),
        }
    }

    pub fn all_robot_tags(&self) -> Vec<RobotTag> {
        self.robot_tags.clone()
    }

    pub fn set_robot_tags(&mut self, tags: Vec<RobotTag>) {
        self.robot_tags = tags;
    }

    pub fn validate(&self) -> Result<Vec<String>, crate::AnalysisError> {
        if let Some(calibration) = &self.calibration {
            calibration.validate()?;
        }
        if self.schema_version != 1 || self.name.trim().is_empty() {
            return Err("Expected project schema_version=1 and nonempty name".into());
        }
        if self
            .firmware
            .slot
            .is_some_and(|slot| !(1..=8).contains(&slot))
        {
            return Err("Project firmware slot must be 1–8".into());
        }
        self.scene.validate()?;
        let mut seen_tags = std::collections::BTreeSet::new();
        for tag in self.all_robot_tags() {
            tag.validate()?;
            if !seen_tags.insert(tag.id) {
                return Err(format!("Duplicate robot AprilTag ID {}", tag.id).into());
            }
        }
        let mut warnings = Vec::new();
        if !self.geometry_measured {
            warnings.push(
                "Chassis geometry is not marked measured; default dimensions are illustrative."
                    .into(),
            );
        }
        cad_joints::validate_simulation(&self.simulation_replay_joints)?;
        Ok(warnings)
    }
}

/// Surveyed tag36h11 mounted rigidly on the robot for external pose observation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotTag {
    pub id: u32,
    /// Side length of the outer black square.
    pub size_m: f64,
    /// Tag center height above the field floor.
    pub height_m: f64,
    /// Tag center measured from the robot tracking origin.
    pub right_m: f64,
    pub forward_m: f64,
    /// Top yaw for a top mount. For a side mount, rotates the outward normal
    /// from rearward, counterclockwise viewed from above.
    pub top_yaw_rad: f64,
    /// Vertical print with its canonical top pointing up.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub side_mount: bool,
}

impl RobotTag {
    /// Unit vectors in robot right, forward, up coordinates.
    pub fn axes(&self) -> ([f64; 3], [f64; 3]) {
        let (sin, cos) = self.top_yaw_rad.sin_cos();
        let top = if self.side_mount {
            [0., 0., 1.]
        } else {
            [-sin, cos, 0.]
        };
        ([cos, sin, 0.], top)
    }

    pub fn validate(&self) -> Result<(), crate::AnalysisError> {
        if !(200..=255).contains(&self.id) {
            return Err("Robot tag36h11 ID must be between 200 and 255".into());
        }
        if ![
            self.size_m,
            self.height_m,
            self.right_m,
            self.forward_m,
            self.top_yaw_rad,
        ]
        .into_iter()
        .all(|value| (value as f32).is_finite())
            || self.size_m as f32 <= 0.0
            || self.height_m as f32 <= 0.0
        {
            return Err(
                "Robot tag requires finite measurements and positive size and height".into(),
            );
        }
        Ok(())
    }
}
