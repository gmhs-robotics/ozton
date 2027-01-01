use std::collections::{BTreeMap, BTreeSet};

use cargo_metadata::{Artifact, Metadata, TargetKind};

use super::*;

pub(super) struct Selection {
    pub package: String,
    pub binary: String,
    pub package_id: String,
    profile: &'static str,
    candidates: BTreeMap<PathBuf, BTreeSet<String>>,
    channels: BTreeSet<String>,
    seen: BTreeSet<String>,
}

fn invalid(message: impl Into<String>) -> V5Error {
    V5Error::FirmwareSelection(message.into())
}

impl Selection {
    pub fn resolve(opts: &BuildOptions, metadata: &str) -> V5Result<Self> {
        let metadata: Metadata = serde_json::from_str(metadata)
            .map_err(|e| invalid(format!("Invalid Cargo metadata: {e}")))?;
        let manifest = opts.project_dir.join("Cargo.toml").canonicalize()?;
        let package = metadata
            .packages
            .into_iter()
            .find(|p| p.manifest_path.as_std_path().canonicalize().as_ref().ok() == Some(&manifest))
            .ok_or_else(|| {
                invalid(format!(
                    "Select a firmware package in {}",
                    manifest.display()
                ))
            })?;
        let bins: BTreeSet<_> = package
            .targets
            .iter()
            .filter(|t| t.is_bin())
            .map(|t| t.name.as_str())
            .collect();
        let requested = opts.extra_args.iter().enumerate().find_map(|(i, arg)| {
            if arg == "--bin" {
                opts.extra_args.get(i + 1).map(String::as_str)
            } else {
                arg.strip_prefix("--bin=")
            }
        });
        let binary = requested
            .or(package.default_run.as_deref())
            .or_else(|| {
                if bins.len() == 1 {
                    bins.first().copied()
                } else {
                    None
                }
            })
            .filter(|bin| bins.contains(bin))
            .ok_or_else(|| {
                invalid(format!(
                    "Select package.default-run for {}. Available binaries: {bins:?}",
                    package.name
                ))
            })?;
        Ok(Self {
            package: package.name.to_string(),
            binary: binary.into(),
            package_id: package.id.repr,
            profile: if opts.release { "release" } else { "debug" },
            candidates: BTreeMap::new(),
            channels: BTreeSet::new(),
            seen: BTreeSet::new(),
        })
    }

    fn in_profile(&self, dir: Option<&Path>) -> bool {
        dir.is_some_and(|dir| dir.ends_with(Path::new(V5_TARGET_TRIPLE).join(self.profile)))
    }

    pub fn record(&mut self, built: Artifact) {
        if built.profile.test {
            return;
        }
        if built.target.name == "ozton"
            && built.target.kind.contains(&TargetKind::Lib)
            && built.filenames.iter().any(|path| {
                let dir = path.as_std_path().parent();
                self.in_profile(dir)
                    || self.in_profile(dir.filter(|p| p.ends_with("deps")).and_then(Path::parent))
            })
        {
            self.channels.extend(
                built
                    .features
                    .iter()
                    .filter(|f| f.starts_with("log-"))
                    .map(|f| format!("ozton/{f}")),
            );
        }
        let Some(path) = built.executable else { return };
        if !built.target.is_bin() {
            return;
        }
        self.seen.insert(format!(
            "{} --bin {} ({path})",
            built.package_id, built.target.name
        ));
        if built.package_id.repr == self.package_id
            && built.target.name == self.binary
            && self.in_profile(path.as_std_path().parent())
        {
            self.candidates
                .entry(path.into_std_path_buf())
                .or_default()
                .extend(built.features);
        }
    }

    pub fn finish(mut self) -> V5Result<FirmwareElf> {
        if self.candidates.len() != 1 {
            return Err(invalid(format!(
                "Expected one {} --bin {} for {V5_TARGET_TRIPLE}/{}. Found {} matching executables. Cargo reported: {:?}",
                self.package,
                self.binary,
                self.profile,
                self.candidates.len(),
                self.seen
            )));
        }
        let (path, mut features) = self.candidates.pop_first().ok_or(V5Error::NoElfArtifact)?;
        features.append(&mut self.channels);
        Ok(FirmwareElf {
            package_id: self.package_id,
            binary: self.binary,
            path,
            features: features.into_iter().collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn selection() -> Selection {
        Selection {
            package: "robot".into(),
            binary: "main".into(),
            package_id: "robot@1".into(),
            profile: "release",
            candidates: BTreeMap::new(),
            channels: BTreeSet::new(),
            seen: BTreeSet::new(),
        }
    }

    fn artifact(path: &str) -> serde_json::Result<Artifact> {
        serde_json::from_value(json!({
            "package_id":"robot@1",
            "target":{"name":"main","kind":["bin"],"crate_types":["bin"],"src_path":"main.rs"},
            "profile":{"opt_level":"s","debug_assertions":false,"overflow_checks":false,"test":false},
            "features":["logging"],"filenames":[], "executable":path, "fresh":false
        }))
    }

    #[test]
    fn order_and_cache_do_not_choose_the_executable() -> Result<(), Box<dyn std::error::Error>> {
        let path = "target/thumbv7a-vex-v5/release/main";
        let mut fresh = artifact(path)?;
        fresh.fresh = true;
        let mut dep = artifact("other/thumbv7a-vex-v5/release/main")?;
        dep.package_id.repr = "dep@1".into();
        let mut other = artifact("target/thumbv7a-vex-v5/release/demo")?;
        other.target.name = "demo".into();
        let mut example = other.clone();
        example.target.name = "main".into();
        example.target.kind = vec![TargetKind::Example];
        let mut messages = vec![
            fresh,
            dep,
            other,
            example,
            artifact(path)?,
            artifact("target/release/main")?,
            artifact("target/thumbv7a-vex-v5/debug/main")?,
        ];
        for _ in 0..2 {
            let mut s = selection();
            for artifact in &messages {
                s.record(artifact.clone());
            }
            let result = s.finish()?;
            assert_eq!(result.path, Path::new(path));
            assert_eq!(result.features, ["logging"]);
            messages.reverse();
        }
        Ok(())
    }

    #[test]
    fn missing_or_distinct_outputs_fail_closed() -> serde_json::Result<()> {
        assert!(selection().finish().is_err());
        let mut s = selection();
        for target in ["a", "b"] {
            s.record(artifact(&format!("{target}/thumbv7a-vex-v5/release/main"))?);
        }
        assert!(
            matches!(s.finish(), Err(V5Error::FirmwareSelection(e)) if e.contains("a/") && e.contains("b/"))
        );
        Ok(())
    }
}
