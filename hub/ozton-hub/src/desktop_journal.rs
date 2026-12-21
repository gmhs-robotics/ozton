//! Persistent Hub diagnostics and a bounded live console.
use std::{
    collections::VecDeque,
    fs::{self, File, OpenOptions},
    io::{self, Write},
    path::{Path, PathBuf},
    sync::{Mutex, OnceLock},
    time::{SystemTime, UNIX_EPOCH},
};

use serde_json::json;

struct Journal {
    path: PathBuf,
    file: Mutex<File>,
}
static JOURNAL: OnceLock<Option<Journal>> = OnceLock::new();
static LINES: Mutex<(usize, VecDeque<String>)> = Mutex::new((0, VecDeque::new()));

fn now_ms() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}
fn create(dir: &Path) -> io::Result<Journal> {
    fs::create_dir_all(dir)?;
    let path = dir.join(format!("hub-{}-{}.jsonl", now_ms(), std::process::id()));
    let file = OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(&path)?;
    Ok(Journal {
        path,
        file: Mutex::new(file),
    })
}
fn journal() -> Option<&'static Journal> {
    JOURNAL
        .get_or_init(|| {
            let dir = std::env::var_os("OZTON_HUB_LOG_DIR")
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    crate::prefs_path()
                        .parent()
                        .unwrap_or(Path::new("."))
                        .join("logs")
                });
            match create(&dir).or_else(|_| create(&std::env::temp_dir().join("ozton-hub-logs"))) {
                Ok(j) => Some(j),
                Err(e) => {
                    eprintln!("Hub diagnostic log unavailable: {e}");
                    None
                }
            }
        })
        .as_ref()
}
pub(crate) fn path() -> Option<&'static Path> {
    journal().map(|j| j.path.as_path())
}
fn write_event(file: &mut File, level: &str, source: &str, message: &str) -> io::Result<()> {
    serde_json::to_writer(
        &mut *file,
        &json!({"time_unix_ms":now_ms(), "level":level, "source":source, "message":message}),
    )?;
    file.write_all(b"\n")?;
    file.flush()
}
pub(crate) fn event(level: &str, source: &str, message: impl AsRef<str>) {
    let message = message.as_ref();
    if let Some(j) = journal() {
        if let Ok(mut file) = j.file.lock() {
            if let Err(e) = write_event(&mut file, level, source, message) {
                eprintln!("Hub log write failed: {e}");
            }
        }
    }
    if let Ok(mut lines) = LINES.lock() {
        for line in message.lines() {
            lines.0 += 1;
            lines.1.push_back(format!("[{source}] {level} {line}"));
            if lines.1.len() > 4000 {
                lines.1.pop_front();
            }
        }
    }
}
pub(crate) fn snapshot() -> (usize, Vec<String>) {
    LINES
        .lock()
        .map(|lines| (lines.0, lines.1.iter().cloned().collect()))
        .unwrap_or_default()
}
pub(crate) fn initialize() {
    event(
        "INFO",
        "hub",
        format!(
            "started version={} os={} arch={} pid={}",
            env!("CARGO_PKG_VERSION"),
            std::env::consts::OS,
            std::env::consts::ARCH,
            std::process::id()
        ),
    );
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        if let Some(Some(j)) = JOURNAL.get() {
            if let Ok(mut file) = j.file.try_lock() {
                let _ = write_event(&mut file, "ERROR", "panic", &info.to_string());
                let _ = file.sync_data();
            }
        }
        previous(info);
    }));
}
pub(crate) fn export(destination: &Path) -> io::Result<()> {
    let j = journal().ok_or_else(|| io::Error::other("Hub diagnostic log unavailable"))?;
    let mut file = j
        .file
        .lock()
        .map_err(|_| io::Error::other("Hub diagnostic lock poisoned"))?;
    file.flush()?;
    if destination == j.path
        || destination
            .canonicalize()
            .ok()
            .zip(j.path.canonicalize().ok())
            .is_some_and(|(a, b)| a == b)
    {
        return Ok(());
    }
    fs::copy(&j.path, destination)?;
    Ok(())
}
#[cfg(test)]
#[test]
fn multiline_event_is_one_json_record() {
    let dir = tempfile::tempdir().unwrap();
    let j = create(dir.path()).unwrap();
    write_event(&mut j.file.lock().unwrap(), "ERROR", "build", "one\ntwo").unwrap();
    let s = fs::read_to_string(&j.path).unwrap();
    assert_eq!(s.lines().count(), 1);
    assert_eq!(
        serde_json::from_str::<serde_json::Value>(&s).unwrap()["message"],
        "one\ntwo"
    );
}
