//! Shared host diagnostics location and JSONL writer.
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    sync::Mutex,
    time::{SystemTime, UNIX_EPOCH},
};

use serde::Serialize;

pub fn settings_dir() -> PathBuf {
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|path| PathBuf::from(path).join(".config")))
        .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
        .unwrap_or_else(|| PathBuf::from("."))
        .join("ozton-hub")
}

pub fn directory() -> PathBuf {
    std::env::var_os("OZTON_HUB_LOG_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| settings_dir().join("logs"))
}

fn now_ms() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}

#[derive(Clone, Copy, Serialize)]
pub struct Event<'a> {
    pub level: &'a str,
    pub source: &'a str,
    pub message: &'a str,
}

pub struct Journal {
    path: PathBuf,
    file: Mutex<File>,
}

impl Journal {
    pub fn open(process: &'static str) -> io::Result<Self> {
        Self::create(&directory(), process)
    }

    fn create(dir: &Path, process: &str) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let path = dir.join(format!(
            "{process}-{}-{}.jsonl",
            now_ms(),
            std::process::id()
        ));
        let mut options = OpenOptions::new();
        options.create_new(true).write(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o600);
        }
        let file = options.open(&path)?;
        Ok(Self {
            path,
            file: Mutex::new(file),
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn record(&self, event: Event<'_>) -> io::Result<()> {
        self.append([event], false)
    }

    /// Persist a batch before acknowledging receipt to a remote producer.
    pub fn commit<'a>(&self, events: impl IntoIterator<Item = Event<'a>>) -> io::Result<()> {
        self.append(events, true)
    }

    fn append<'a>(
        &self,
        events: impl IntoIterator<Item = Event<'a>>,
        sync: bool,
    ) -> io::Result<()> {
        let mut bytes = Vec::new();
        for event in events {
            encode(&mut bytes, event)?;
        }
        let mut file = self
            .file
            .lock()
            .map_err(|_| io::Error::other("diagnostic journal lock poisoned"))?;
        let start = file.stream_position()?;
        let result =
            file.write_all(&bytes)
                .and_then(|()| if sync { file.sync_data() } else { Ok(()) });
        if result.is_err() {
            // A short write may leave a partial JSON line at the end of the file.
            file.set_len(start)?;
            file.seek(SeekFrom::Start(start))?;
        }
        result
    }

    pub fn try_record_crash(&self, message: &str) {
        if let Ok(mut file) = self.file.try_lock() {
            let _ = encode(
                &mut *file,
                Event {
                    level: "ERROR",
                    source: "panic",
                    message,
                },
            );
            let _ = file.sync_data();
        }
    }
}

fn encode(mut out: impl Write, event: Event<'_>) -> io::Result<()> {
    #[derive(Serialize)]
    struct Row<'a> {
        time_unix_ms: u128,
        #[serde(flatten)]
        event: Event<'a>,
    }

    serde_json::to_writer(
        &mut out,
        &Row {
            time_unix_ms: now_ms(),
            event,
        },
    )?;
    out.write_all(b"\n")
}

#[cfg(test)]
#[test]
fn a_multiline_event_is_one_shared_json_record() {
    let dir = tempfile::tempdir().unwrap();
    let journal = Journal::create(dir.path(), "hub").unwrap();
    let events = [
        Event {
            level: "ERROR",
            source: "build",
            message: "one\ntwo",
        },
        Event {
            level: "INFO",
            source: "iPhone",
            message: "three",
        },
    ];
    journal.commit(events).unwrap();
    let rows: Vec<serde_json::Value> = fs::read_to_string(journal.path())
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["message"], "one\ntwo");
    assert_eq!(rows[1]["source"], "iPhone");
}
