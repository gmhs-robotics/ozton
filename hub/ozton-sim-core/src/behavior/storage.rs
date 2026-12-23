use std::{fs, path::Path};

use super::*;
const FILE: &str = "behaviors.json";
impl Library {
    pub fn load(root: &Path) -> Result<Self, String> {
        let file = root.join(FILE);
        let bytes = match fs::read(&file) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Self::default()),
            Err(e) => return Err(e.to_string()),
        };
        let doc: Self = serde_json::from_slice(&bytes).map_err(|e| format!("{FILE}: {e}"))?;
        doc.validate()?;
        Ok(doc)
    }
    pub fn save(&self, root: &Path, previous: &Self) -> Result<(), String> {
        self.validate()?;
        let mut tmp = tempfile::NamedTempFile::new_in(root).map_err(|e| e.to_string())?;
        serde_json::to_writer_pretty(&mut tmp, self).map_err(|e| e.to_string())?;
        tmp.as_file().sync_all().map_err(|e| e.to_string())?;
        if Self::load(root)? != *previous {
            return Err("Behavior profiles changed on disk. Reload before saving.".into());
        }
        tmp.persist(root.join(FILE)).map_err(|e| e.to_string())?;
        Ok(())
    }
    pub fn assigned(&self, route: &str) -> &[String] {
        self.routes.get(route).map_or(&[], Vec::as_slice)
    }
    pub fn validate(&self) -> Result<(), String> {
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
                    return Err(format!("Invalid or repeated assignment on {route}"));
                }
                partner += p
                    .nodes
                    .iter()
                    .filter(|n| matches!(n.op, Op::Partner { .. }))
                    .count();
            }
            if partner > 1 {
                return Err(format!("{route}: assign only one partner controller"));
            }
        }
        Ok(())
    }
}
