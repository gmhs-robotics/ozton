use std::{
    fs, io,
    path::{Path, PathBuf},
};

use serde_json::{json, Value};

use super::load;

#[derive(Default, serde::Deserialize)]
#[serde(default)]
pub struct RunQuery {
    pub include_batches: Option<bool>,
    pub source: Option<String>,
    pub commit: Option<String>,
    pub route: Option<String>,
    pub job: Option<String>,
    pub seed: Option<u64>,
    pub offset: Option<usize>,
    pub limit: Option<usize>,
}

pub fn run_revision(commit: &str, dirty: bool) -> String {
    if commit.len() < 7 || !commit.bytes().all(|b| b.is_ascii_hexdigit()) {
        return "unknown".into();
    }
    let head = &commit[..commit.len().min(12)];
    if dirty {
        format!("{head}-dirty")
    } else {
        head.to_owned()
    }
}

pub fn project_revision(root: &Path) -> String {
    let (head, dirty) = crate::deploy::revision(root);
    run_revision(head.as_deref().unwrap_or_default(), dirty.unwrap_or(false))
}

fn slug(route: &str) -> String {
    route
        .split(|c: char| !c.is_alphanumeric())
        .filter(|word| !word.is_empty())
        .collect::<Vec<_>>()
        .join("-")
        .to_lowercase()
        .chars()
        .take(48)
        .collect()
}

pub fn simulation_directory(root: &Path, revision: &str, route: &str) -> PathBuf {
    super::runs_dir(root)
        .join("simulation")
        .join(revision)
        .join(format!("route-{}", slug(route)))
}

const SOURCES: &[&str] = &["simulation", "camera", "usb", "mixed", "sd", "archive"];

pub fn run_files(base: &Path, include_batches: bool) -> io::Result<Vec<fs::DirEntry>> {
    fn visit(
        dir: &Path,
        depth: usize,
        batches: bool,
        files: &mut Vec<fs::DirEntry>,
    ) -> io::Result<()> {
        for entry in fs::read_dir(dir)? {
            let entry = entry?;
            let kind = entry.file_type()?;
            if kind.is_file()
                && entry
                    .path()
                    .extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("log"))
            {
                files.push(entry);
            } else if kind.is_dir() && depth < 5 {
                let filename = entry.file_name();
                let name = filename.to_string_lossy();
                if name.starts_with("batch-") {
                    if !batches {
                        continue;
                    }
                } else if depth == 0 && !SOURCES.contains(&name.as_ref()) {
                    continue;
                }
                visit(&entry.path(), depth + 1, batches, files)?;
            }
        }
        Ok(())
    }
    let mut files = Vec::new();
    if base.try_exists()? && !base.is_symlink() {
        visit(base, 0, include_batches, &mut files)?;
    }
    Ok(files)
}

pub fn list_runs(root: &Path, query: RunQuery) -> Result<Value, crate::AnalysisError> {
    let paths = ozton_robot::document::ProjectPaths::read(root)?;
    let base = paths.runs_path(root);
    if !paths.robot_path(root).is_file() {
        return Err("Missing robot document".into());
    }
    let limit = query.limit.unwrap_or(25);
    if !(1..=1000).contains(&limit) {
        return Err("Run list limit must be 1..1000".into());
    }
    let offset = query.offset.unwrap_or_default();
    let include =
        query.include_batches.unwrap_or(false) || query.job.is_some() || query.seed.is_some();
    let mut files = Vec::new();
    for entry in run_files(&base, include)? {
        let path = entry.path();
        let relative = path.strip_prefix(&base).map_err(io::Error::other)?;
        let parents: Vec<_> = relative
            .parent()
            .into_iter()
            .flat_map(Path::iter)
            .filter_map(|p| p.to_str())
            .collect();
        let stem = relative
            .file_stem()
            .and_then(|v| v.to_str())
            .unwrap_or_default();
        let job = parents.iter().find_map(|p| p.strip_prefix("batch-"));
        let source = if job.is_some() {
            "simulation"
        } else {
            parents.first().copied().unwrap_or("unknown")
        };
        let commit = parents
            .get(1)
            .copied()
            .filter(|s| s.len() >= 7 && s.bytes().take(7).all(|b| b.is_ascii_hexdigit()));
        let route = parents.iter().find_map(|p| p.strip_prefix("route-"));
        let seed = if job.is_some() {
            stem.rsplit_once('-')
                .and_then(|(_, seed)| seed.parse::<u64>().ok())
        } else {
            stem.rsplit_once("-seed-")
                .and_then(|(_, seed)| seed.parse().ok())
        };
        if query.source.as_deref().is_some_and(|s| source != s)
            || query
                .commit
                .as_deref()
                .is_some_and(|prefix| commit.is_none_or(|c| !c.starts_with(prefix)))
            || query
                .route
                .as_deref()
                .is_some_and(|r| route != Some(slug(r).as_str()))
            || query.job.as_deref().is_some_and(|id| job != Some(id))
            || query.seed.is_some_and(|n| seed != Some(n))
        {
            continue;
        }
        let metadata = match entry.metadata() {
            Ok(m) => m,
            Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
            Err(e) => return Err(e.into()),
        };
        let modified = metadata
            .modified()?
            .duration_since(std::time::UNIX_EPOCH)
            .ok()
            .map(|d| d.as_millis());
        files.push(json!({"path":path,"bytes":metadata.len(),"modified_unix_ms":modified,"source_hint":source,"commit":commit,"route":route,"job":job,"seed":seed}));
    }
    files.sort_by(|a, b| {
        b["modified_unix_ms"]
            .as_u64()
            .cmp(&a["modified_unix_ms"].as_u64())
            .then_with(|| a["path"].as_str().cmp(&b["path"].as_str()))
    });
    let total = files.len();
    let page: Vec<_> = files.into_iter().skip(offset).take(limit).collect();
    let next = offset.saturating_add(page.len());
    Ok(json!({"runs":page,"total":total,"next_offset":(next < total).then_some(next)}))
}

#[test]
fn filters_do_not_decode_or_follow_links() -> Result<(), crate::AnalysisError> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    fs::write(
        root.join("Cargo.toml"),
        "[package.metadata.ozton]\ngame='override'",
    )?;
    fs::write(root.join("robot.ozton"), [])?;
    let batch = simulation_directory(root, "123456789abc-dirty", "Blue Tower").join("batch-42");
    fs::create_dir_all(&batch)?;
    fs::write(batch.join("0001-248.log"), b"deliberately not a log")?;
    fs::write(batch.join("0002-312.log"), [])?;
    #[cfg(unix)]
    std::os::unix::fs::symlink(&batch, batch.join("loop"))?;
    assert_eq!(list_runs(root, RunQuery::default())?["total"], 0);
    let query = serde_json::from_value(
        json!({"commit":"1234567","route":"Blue Tower","job":"42","seed":248}),
    )?;
    let page = list_runs(root, query)?;
    assert_eq!(page["total"], 1);
    assert_eq!(page["runs"][0]["source_hint"], "simulation");
    Ok(())
}

pub fn import(root: &Path, input: &Path) -> Result<Value, crate::AnalysisError> {
    load(root)?;
    if !input
        .extension()
        .and_then(|v| v.to_str())
        .is_some_and(|v| v.eq_ignore_ascii_case("log"))
    {
        return Err("Expected a .log file".into());
    }
    let sessions = crate::log::read(input)?;
    if sessions.iter().all(|session| session.rows.is_empty()) {
        return Err("No valid OZLOG telemetry records".into());
    }
    let name = input.file_name().ok_or("Missing filename")?;
    let build = sessions
        .iter()
        .flat_map(|s| &s.rows)
        .find(|row| row.kind == "BUILD");
    let revision = build
        .map(|row| run_revision(row.text("commit"), row.text("tree") == "dirty"))
        .unwrap_or_else(|| "unknown".into());
    let dir = super::runs_dir(root).join("sd").join(revision);
    fs::create_dir_all(&dir)?;
    let destination = dir.join(name);
    let mut src = fs::File::open(input)?;
    let mut dst = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&destination)?;
    let bytes = match io::copy(&mut src, &mut dst) {
        Ok(n) => n,
        Err(e) => {
            drop(dst);
            fs::remove_file(&destination)?;
            return Err(e.into());
        }
    };
    Ok(json!({"path": destination, "bytes": bytes, "sessions": sessions.len()}))
}
