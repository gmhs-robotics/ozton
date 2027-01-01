use std::{
    collections::BTreeMap,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Graph {
    version: u32,
    name: String,
    nodes: Vec<Node>,
    #[serde(default)]
    layout: BTreeMap<String, [f32; 2]>,
}

fn read_profiles(
    directory: &Path,
    library: &mut Library,
    files: &mut BTreeMap<String, PathBuf>,
) -> Result<(), crate::SimulationError> {
    if directory.is_symlink() {
        return Err("Behavior folders must be inside the project".into());
    }
    for entry in fs::read_dir(directory)? {
        let entry = entry?;
        let path = entry.path();
        let kind = entry.file_type()?;
        if kind.is_dir() {
            read_profiles(&path, library, files)?;
            continue;
        }
        if !kind.is_file() || path.extension().is_none_or(|ext| ext != "json") {
            continue;
        }
        if entry.file_name() == "_routes.json" {
            continue;
        }
        let mut graph: Graph = serde_json::from_slice(&fs::read(&path)?)
            .map_err(|error| format!("{}: {error}", path.display()))?;
        if graph.version != library.version
            || files.insert(graph.name.clone(), path.clone()).is_some()
        {
            return Err(format!(
                "Duplicate profile or unsupported graph version in {}",
                path.display()
            )
            .into());
        }
        for node in &mut graph.nodes {
            node.xy = graph.layout.remove(&node.id).unwrap_or_default();
        }
        if !graph.layout.is_empty() {
            return Err(format!("Unknown node in {} layout", path.display()).into());
        }
        library
            .profiles
            .insert(graph.name, Profile { nodes: graph.nodes });
    }
    Ok(())
}

fn read_library(
    root: &Path,
) -> Result<(Library, BTreeMap<String, PathBuf>), crate::SimulationError> {
    let dir = root.join("behaviors");
    let mut library = Library::default();
    let mut files = BTreeMap::new();
    if dir.try_exists()? {
        read_profiles(&dir, &mut library, &mut files)?;
        let routes = dir.join("_routes.json");
        if routes.try_exists()? {
            library.routes = serde_json::from_slice(&fs::read(routes)?)?;
        }
    }
    library.validate()?;
    Ok((library, files))
}

impl Library {
    pub const LAUNCH_SETTING: &'static str = "OZTON_SIM_BEHAVIORS";

    pub fn load(root: &Path) -> Result<Self, crate::SimulationError> {
        Ok(read_library(root)?.0)
    }

    pub fn save(&self, root: &Path, previous: &Self) -> Result<(), crate::SimulationError> {
        self.validate()?;
        let dir = root.join("behaviors");
        fs::create_dir_all(&dir)?;
        let local = root.join(".ozton");
        fs::create_dir_all(&local)?;
        let lock = fs::OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(false)
            .open(local.join("behaviors.lock"))?;
        lock.lock()?;
        let (current, mut files) = read_library(root)?;
        if &current != previous {
            return Err("Behavior profiles changed on disk. Reload before saving.".into());
        }
        let mut changes = BTreeMap::new();
        for (name, profile) in &self.profiles {
            let file = files
                .remove(name)
                .unwrap_or_else(|| dir.join(format!("{name}.json")));
            if current.profiles.get(name) == Some(profile) {
                continue;
            }
            if !current.profiles.contains_key(name)
                && (file.try_exists()? || name == "_routes" || name.contains(['/', '\\', ':']))
            {
                return Err(format!("Cannot create behavior file for {name:?}").into());
            }
            let mut nodes = profile.nodes.clone();
            let layout = nodes
                .iter_mut()
                .map(|node| (node.id.clone(), std::mem::take(&mut node.xy)))
                .collect();
            let graph = Graph {
                version: self.version,
                name: name.clone(),
                nodes,
                layout,
            };
            changes.insert(file, serde_json::to_vec_pretty(&graph)?);
        }
        if current.routes != self.routes {
            changes.insert(
                dir.join("_routes.json"),
                serde_json::to_vec_pretty(&self.routes)?,
            );
        }
        let mut staged = Vec::new();
        for (path, bytes) in changes {
            let mut tmp = tempfile::NamedTempFile::new_in(&dir)?;
            tmp.write_all(&bytes)?;
            tmp.as_file().sync_all()?;
            staged.push((path, tmp));
        }
        for (path, tmp) in staged {
            tmp.persist(path)?;
        }
        for path in files.values() {
            fs::remove_file(path)?;
        }
        Ok(())
    }
    pub fn assigned(&self, route: &str) -> &[String] {
        self.routes.get(route).map_or(&[], Vec::as_slice)
    }

    /// Canvas moves have no effect on a running behavior program.
    pub fn same_programs(&self, other: &Self) -> bool {
        self.version == other.version
            && self.routes == other.routes
            && self.profiles.len() == other.profiles.len()
            && self
                .profiles
                .iter()
                .zip(&other.profiles)
                .all(|((name, a), (other_name, b))| {
                    name == other_name
                        && a.nodes.len() == b.nodes.len()
                        && a.nodes
                            .iter()
                            .zip(&b.nodes)
                            .all(|(a, b)| a.id == b.id && a.inputs == b.inputs && a.op == b.op)
                })
    }
    pub fn validate(&self) -> Result<(), crate::SimulationError> {
        self.validate_version()?;
        for (name, profile) in &self.profiles {
            self.compile_profile(name, profile)?;
        }
        for (route, names) in &self.routes {
            self.validate_assignment(route, names)?;
        }
        Ok(())
    }

    pub fn validate_route(&self, route: &str) -> Result<(), crate::SimulationError> {
        self.compile_route(route).map(|_| ())
    }

    pub(super) fn compile_route(
        &self,
        route: &str,
    ) -> Result<Vec<(&str, Vec<program::Instruction>)>, crate::SimulationError> {
        self.validate_version()?;
        let names = self.assigned(route);
        self.validate_assignment(route, names)?;
        names
            .iter()
            .map(|name| {
                self.compile_profile(name, &self.profiles[name])
                    .map(|program| (name.as_str(), program))
            })
            .collect()
    }

    fn compile_profile(
        &self,
        name: &str,
        profile: &Profile,
    ) -> Result<Vec<program::Instruction>, crate::SimulationError> {
        if name.trim().is_empty() || name.contains('/') {
            return Err("Choose a profile name without /".into());
        }
        self.expand(profile)
            .and_then(|p| p.compile())
            .map_err(|error| format!("{name}: {error}").into())
    }

    fn validate_version(&self) -> Result<(), crate::SimulationError> {
        if self.version != 1 {
            return Err("Unsupported behavior graph version".into());
        }
        Ok(())
    }

    fn validate_assignment(
        &self,
        route: &str,
        names: &[String],
    ) -> Result<(), crate::SimulationError> {
        let mut partner = 0;
        for (i, name) in names.iter().enumerate() {
            let profile = self
                .profiles
                .get(name)
                .ok_or_else(|| format!("{route}: unknown profile {name}"))?;
            if names[..i].contains(name) || route.trim().is_empty() {
                return Err(format!("Invalid or repeated assignment on {route}").into());
            }
            partner += profile
                .nodes
                .iter()
                .filter(|n| matches!(n.op, Op::Partner { .. }))
                .count();
        }
        if partner > 1 {
            return Err(format!("{route}: assign only one partner controller").into());
        }
        Ok(())
    }
}
