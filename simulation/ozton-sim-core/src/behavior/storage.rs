use std::{fs, path::Path};

use super::*;
const FILE: &str = "behaviors.json";
impl Library {
    pub const LAUNCH_SETTING: &'static str = "OZTON_SIM_BEHAVIORS";

    pub fn load(root: &Path) -> Result<Self, crate::SimulationError> {
        let file = root.join(FILE);
        let bytes = match fs::read(&file) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Self::default()),
            Err(e) => return Err(e.into()),
        };
        let doc: Self = serde_json::from_slice(&bytes).map_err(|e| format!("{FILE}: {e}"))?;
        doc.validate()?;
        Ok(doc)
    }
    pub fn save(&self, root: &Path, previous: &Self) -> Result<(), crate::SimulationError> {
        self.validate()?;
        let mut tmp = tempfile::NamedTempFile::new_in(root)?;
        serde_json::to_writer_pretty(&mut tmp, self)?;
        tmp.as_file().sync_all()?;
        if Self::load(root)? != *previous {
            return Err("Behavior profiles changed on disk. Reload before saving.".into());
        }
        tmp.persist(root.join(FILE))?;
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
            return Err("Unsupported behaviors.json version".into());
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
