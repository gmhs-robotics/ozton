//! Discover callbacks in the disabled host program, never from CAD or Rust source.
use ozton_simulator::launch::Settings;

use super::*;

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Routine {
    pub label: String,
    #[serde(flatten)]
    pub binding: Choice,
}

impl Routine {
    /// Only infer a label when every binding belongs to the same callback.
    pub fn sole_label(entries: &[Self]) -> Option<&str> {
        let first = entries.first()?;
        entries
            .iter()
            .all(|entry| entry.label == first.label)
            .then_some(&first.label)
    }
}

pub fn routes(root: &Path) -> Result<Vec<Routine>, RunError> {
    let cancel = CancellationToken::new();
    let binary = build(root, &cancel, |_| {})?;
    binary.catalog(root, &cancel)
}

impl Binary {
    pub fn catalog(
        &self,
        root: &Path,
        cancel: &CancellationToken,
    ) -> Result<Vec<Routine>, RunError> {
        // Only reuse results after Cargo has checked project inputs and we have
        // pinned the exact executable. Keep the last successful query bounded.
        static CACHE: Mutex<Option<(PathBuf, String, Vec<Routine>)>> = Mutex::new(None);
        check(cancel)?;
        self.verify()?;
        let key = root.canonicalize()?;
        if let Some((project, digest, entries)) = &*CACHE.lock().unwrap()
            && *project == key
            && *digest == self.sha256
        {
            return Ok(entries.clone());
        }
        let _slot = budget::acquire(cancel)?;
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("routes");
        let mut settings = Settings::default();
        settings.set("OZTON_SIM_MODE", "disabled");
        settings.set("OZTON_SIM_FIELD", "empty");
        settings.set("OZTON_SIM_ROUTE", "");
        settings.set("OZTON_SIM_PLACEMENT", "");
        settings.set("OZTON_SIM_START_POSE", "0,0,0");
        settings.set("OZTON_SIM_SPEED", "sprint");
        settings.set("OZTON_SIM_DURATION_S", "15");
        let mut cmd = Command::new(&self.path);
        settings.configure_child(&mut cmd)?;
        let mut child = cmd
            .current_dir(root)
            .arg("--ozton-catalog")
            .arg(&path)
            .stdout(Stdio::null())
            .spawn()?;
        let start = Instant::now();
        loop {
            match child.try_wait() {
                Ok(Some(status)) if status.success() && path.is_file() => break,
                Ok(None) if !cancel.is_cancelled() && start.elapsed() < Duration::from_secs(20) => {
                    std::thread::sleep(Duration::from_millis(25))
                }
                _ => {
                    let _ = child.kill();
                    let _ = child.wait();
                    check(cancel)?;
                    return Err(RunError::Sim(
                        "Route discovery failed. Use a project with an updated Ozton runtime."
                            .into(),
                    ));
                }
            }
        }
        check(cancel)?;
        let entries = parse(&std::fs::read_to_string(path)?)?;
        *CACHE.lock().unwrap() = Some((key, self.sha256.clone(), entries.clone()));
        Ok(entries)
    }
}

fn parse(raw: &str) -> Result<Vec<Routine>, RunError> {
    let mut entries = Vec::new();
    for line in raw.lines() {
        let columns: Vec<_> = line.split('\t').collect();
        let [
            label,
            setup @ ("skills" | "match"),
            alliance @ ("blue" | "red"),
            side @ ("right" | "left"),
        ] = columns.as_slice()
        else {
            return Err(RunError::Sim("Malformed route binding".into()));
        };
        let entry = Routine {
            label: (*label).into(),
            binding: Choice {
                setup: (*setup).into(),
                alliance: (*alliance).into(),
                side: (*side).into(),
            },
        };
        if label.trim().is_empty() || entries.contains(&entry) {
            return Err(RunError::Sim(format!(
                "Empty or duplicate compiled route {label:?}"
            )));
        }
        entries.push(entry);
    }
    Ok(entries)
}

#[cfg(test)]
mod tests;
