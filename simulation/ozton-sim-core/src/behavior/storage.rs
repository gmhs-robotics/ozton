use std::{fs, path::Path};

use super::*;
const FILE: &str = "behaviors.json";
impl Library {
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
    pub fn validate(&self) -> Result<(), crate::SimulationError> {
        if self.version != 1 {
            return Err("Unsupported behaviors.json version".into());
        }
        for (name, profile) in &self.profiles {
            if name.trim().is_empty() || name.contains('/') {
                return Err("Choose a profile name without /".into());
            }
            self.expand(profile)
                .and_then(|p| p.compile())
                .map_err(|e| format!("{name}: {e}"))?;
        }
        for (route, names) in &self.routes {
            let mut partner = 0;
            for (i, name) in names.iter().enumerate() {
                let p = self
                    .profiles
                    .get(name)
                    .ok_or_else(|| format!("{route}: unknown profile {name}"))?;
                if names[..i].contains(name) || route.trim().is_empty() {
                    return Err(format!("Invalid or repeated assignment on {route}").into());
                }
                partner += p
                    .nodes
                    .iter()
                    .filter(|n| matches!(n.op, Op::Partner { .. }))
                    .count();
            }
            if partner > 1 {
                return Err(format!("{route}: assign only one partner controller").into());
            }
        }
        Ok(())
    }
}
