use std::{
    fs,
    io::{self, BufRead, BufReader, Seek},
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
    if !is_log(input) {
        return Err("Expected a .log file".into());
    }
    let mut file = BufReader::new(fs::File::open(input)?);
    let sessions = crate::log::parse(&mut file)?;
    if sessions.iter().all(|session| session.rows.is_empty()) {
        return Err("No valid OZLOG telemetry records".into());
    }
    let revision = build_rows(&sessions).next().map_or_else(
        || "unknown".into(),
        |row| run_revision(row.text("commit"), row.text("tree") == "dirty"),
    );
    let directory = super::runs_dir(root).join("sd").join(revision);
    let destination = directory.join(input.file_name().ok_or("Missing filename")?);
    let (staged, bytes) = stage_import(&directory, &mut file)?;
    staged
        .persist_noclobber(&destination)
        .map_err(|error| error.error)?;
    Ok(json!({"path": destination, "bytes": bytes, "sessions": sessions.len()}))
}

#[derive(Default)]
pub struct SdImport {
    pub paths: Vec<PathBuf>,
    pub errors: Vec<String>,
}

pub fn import_sd_runs(
    root: &Path,
    card: &Path,
    commit: &str,
) -> Result<SdImport, crate::AnalysisError> {
    if !matches!(commit.len(), 40 | 64) || !commit.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err("Expected the full Git commit of a staged build".into());
    }
    load(root)?;
    let mut result = SdImport::default();
    let mut candidates = Vec::new();
    for entry in fs::read_dir(card)? {
        let entry = entry?;
        let path = entry.path();
        if is_log(&path) && entry.file_type()?.is_file() {
            candidates.push(path);
        }
    }
    candidates.sort();
    let base = super::runs_dir(root).join("sd");
    for path in candidates {
        match import_sd_run(&base, &path, commit) {
            Ok(Some(path)) => result.paths.push(path),
            Ok(None) => {}
            Err(error) => result.errors.push(format!("{}: {error}", path.display())),
        }
    }
    result.paths.sort();
    result.paths.dedup();
    Ok(result)
}

fn is_log(path: &Path) -> bool {
    path.extension()
        .is_some_and(|extension| extension.eq_ignore_ascii_case("log"))
}

fn build_rows(sessions: &[crate::log::Session]) -> impl Iterator<Item = &crate::log::Row> {
    sessions
        .iter()
        .flat_map(|session| &session.rows)
        .filter(|row| row.kind == "BUILD")
}

fn import_sd_run(
    base: &Path,
    path: &Path,
    commit: &str,
) -> Result<Option<PathBuf>, crate::AnalysisError> {
    let mut file = BufReader::new(fs::File::open(path)?);
    let sessions = crate::log::parse(&mut file)?;
    let mut builds = build_rows(&sessions);
    let Some(build) = builds.next() else {
        return Ok(None);
    };
    if !build.text("commit").eq_ignore_ascii_case(commit)
        || builds.any(|row| !row.text("commit").eq_ignore_ascii_case(commit))
    {
        return Ok(None);
    }
    let revision = run_revision(&commit.to_ascii_lowercase(), build.text("tree") == "dirty");
    let directory = base.join(revision);
    let name = path.file_name().ok_or("Missing filename")?;
    let stem = path.file_stem().ok_or("Missing filename stem")?;
    let mut staged = None;
    for index in 0..=u64::MAX {
        let destination = if index == 0 {
            directory.join(name)
        } else {
            let mut name = stem.to_os_string();
            name.push(format!("-{index}.log"));
            directory.join(name)
        };
        if same_recording(&mut file, &destination)? {
            return Ok(Some(destination));
        }
        let temp = match staged.take() {
            Some(temp) => temp,
            None => stage_import(&directory, &mut file)?.0,
        };
        match temp.persist_noclobber(&destination) {
            Ok(_) => return Ok(Some(destination)),
            Err(error) if error.error.kind() == io::ErrorKind::AlreadyExists => {
                if same_recording(&mut file, &destination)? {
                    return Ok(Some(destination));
                }
                staged = Some(error.file);
            }
            Err(error) => return Err(error.error.into()),
        }
    }
    Err("SD recording filename space exhausted".into())
}

fn stage_import(
    directory: &Path,
    source: &mut BufReader<fs::File>,
) -> io::Result<(tempfile::NamedTempFile, u64)> {
    fs::create_dir_all(directory)?;
    source.rewind()?;
    let mut staged = tempfile::NamedTempFile::new_in(directory)?;
    let bytes = io::copy(source, &mut staged)?;
    Ok((staged, bytes))
}

fn same_recording(source: &mut BufReader<fs::File>, destination: &Path) -> io::Result<bool> {
    let metadata = match fs::symlink_metadata(destination) {
        Ok(metadata) => metadata,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(false),
        Err(error) => return Err(error),
    };
    if !metadata.is_file() || metadata.len() != source.get_ref().metadata()?.len() {
        return Ok(false);
    }
    let mut destination = BufReader::new(fs::File::open(destination)?);
    source.rewind()?;
    loop {
        let left = source.fill_buf()?;
        let right = destination.fill_buf()?;
        let count = left.len().min(right.len());
        if count == 0 {
            return Ok(left.is_empty() && right.is_empty());
        }
        if left[..count] != right[..count] {
            return Ok(false);
        }
        source.consume(count);
        destination.consume(count);
    }
}

#[test]
fn sd_import_uses_build_commits_and_reuses_saved_runs() -> Result<(), crate::AnalysisError> {
    use ozton_log::{encode, Value};

    let project = tempfile::tempdir()?;
    super::init(project.path(), "Demo".into())?;
    let card = tempfile::tempdir()?;
    let other_card = tempfile::tempdir()?;
    let commit = "abcdef0123456789abcdef0123456789abcdef01";
    let other_commit = "abcdef0123456789abcdef0123456789abcdef02";
    let write_run = |path: &Path, commit: &str, dirty: bool, run: u64| -> io::Result<()> {
        let mut bytes = ozton_log::FILE_HEADER.to_vec();
        let mut packet = Vec::new();
        encode(
            &mut packet,
            "BUILD",
            Some(std::time::Duration::ZERO),
            [
                ("commit", Value::Text(commit)),
                ("tree", Value::Text(if dirty { "dirty" } else { "clean" })),
            ],
        )?;
        bytes.extend_from_slice(&packet);
        encode(
            &mut packet,
            "EVENT",
            Some(std::time::Duration::from_secs(1)),
            [("run", Value::Unsigned(run))],
        )?;
        bytes.extend_from_slice(&packet);
        fs::write(path, bytes)
    };
    let first = card.path().join("abcdef0-1.log");
    write_run(&first, commit, false, 1)?;
    write_run(&card.path().join("renamed.LOG"), commit, true, 2)?;
    write_run(&card.path().join("abcdef0-3.log"), other_commit, false, 3)?;
    fs::write(card.path().join("broken.log"), b"not OZLOG")?;
    #[cfg(unix)]
    std::os::unix::fs::symlink(&first, card.path().join("linked.log"))?;

    let batch = import_sd_runs(project.path(), card.path(), commit)?;
    assert_eq!(batch.paths.len(), 2, "{:?}", batch.errors);
    assert_eq!(batch.errors.len(), 1);
    let base = super::runs_dir(project.path()).join("sd");
    let original = base.join("abcdef012345/abcdef0-1.log");
    let dirty = base.join("abcdef012345-dirty/renamed.LOG");
    assert!(batch.paths.contains(&original));
    assert!(batch.paths.contains(&dirty));
    assert_eq!(fs::read(&original)?, fs::read(&first)?);
    assert_eq!(
        import_sd_runs(project.path(), card.path(), commit)?.paths,
        batch.paths
    );

    let collision = other_card.path().join("abcdef0-1.log");
    write_run(&collision, commit, false, 4)?;
    let second = import_sd_runs(project.path(), other_card.path(), commit)?;
    let renamed = base.join("abcdef012345/abcdef0-1-1.log");
    assert_eq!(second.paths, std::slice::from_ref(&renamed));
    assert_eq!(fs::read(renamed)?, fs::read(collision)?);
    assert_eq!(fs::read(original)?, fs::read(first)?);
    assert_eq!(
        import_sd_runs(project.path(), other_card.path(), commit)?.paths,
        second.paths
    );
    assert_eq!(run_files(&super::runs_dir(project.path()), false)?.len(), 3);
    Ok(())
}
