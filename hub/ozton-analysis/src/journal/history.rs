//! Read complete Output records, including earlier launches, without opening a writer.
use std::{
    fs,
    io::{self, Read, Seek, SeekFrom},
    path::Path,
};

use serde::{Deserialize, Serialize};

#[derive(Deserialize, Serialize)]
struct Entry {
    time_unix_ms: u64,
    level: String,
    source: String,
    message: String,
}

#[derive(Serialize)]
pub struct Page {
    journal: Option<String>,
    items: Vec<Entry>,
    skipped: usize,
    next_cursor: Option<String>,
}

#[derive(Default, Deserialize)]
pub struct Query {
    process: Option<String>,
    source: Option<String>,
    level: Option<String>,
    contains: Option<String>,
    since_ms: Option<u64>,
    cursor: Option<String>,
    limit: Option<usize>,
}

fn journal_name(name: &str) -> bool {
    let Some((process, rest)) = name.strip_suffix(".jsonl").and_then(|s| s.split_once('-')) else {
        return false;
    };
    matches!(process, "hub" | "mcp")
        && rest
            .split_once('-')
            .is_some_and(|(time, pid)| time.parse::<u64>().is_ok() && pid.parse::<u32>().is_ok())
}

fn sensitive(message: &str) -> bool {
    let text = message.to_ascii_lowercase();
    [
        "bearer ",
        "authorization",
        "password",
        "token",
        "secret",
        "api_key",
        "api-key",
        "private key",
        "ghp_",
        "github_pat_",
        "access_key",
        "cookie:",
    ]
    .iter()
    .any(|marker| text.contains(marker))
        || (text.contains("://") && text.contains('@'))
}

impl Query {
    pub fn read(self) -> io::Result<Page> {
        self.read_in(&super::directory())
    }

    fn read_in(self, dir: &Path) -> io::Result<Page> {
        let limit = self.limit.unwrap_or(100);
        let invalid = || {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "Invalid Output process (hub or mcp), cursor or limit (1..200)",
            )
        };
        let process = self.process.as_deref().unwrap_or("hub");
        if !matches!(process, "hub" | "mcp") || !(1..=200).contains(&limit) {
            return Err(invalid());
        }
        let mut page = Page {
            journal: None,
            items: Vec::new(),
            skipped: 0,
            next_cursor: None,
        };
        let entries = match fs::read_dir(dir) {
            Ok(entries) => entries,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(page),
            Err(e) => return Err(e),
        };
        let mut files = Vec::new();
        for entry in entries {
            let entry = entry?;
            let Ok(name) = entry.file_name().into_string() else {
                continue;
            };
            if journal_name(&name) && name.starts_with(process) && entry.file_type()?.is_file() {
                files.push((name, entry.metadata()?.len()));
            }
        }
        files.sort_by_key(|(name, _)| {
            std::cmp::Reverse((
                name.split('-').nth(1).and_then(|s| s.parse::<u64>().ok()),
                name.clone(),
            ))
        });
        let (index, end) = if let Some(cursor) = self.cursor {
            let (name, position) = cursor.split_once(':').ok_or_else(invalid)?;
            let index = files
                .iter()
                .position(|(file, _)| file == name)
                .ok_or_else(invalid)?;
            (index, position.parse::<u64>().map_err(|_| invalid())?)
        } else if let Some((_, len)) = files.first() {
            (0, *len)
        } else {
            return Ok(page);
        };
        let (name, length) = files.get(index).ok_or_else(invalid)?;
        if end > *length {
            return Err(invalid());
        }
        page.journal = Some(name.clone());
        page.next_cursor = files
            .get(index + 1)
            .map(|(file, len)| format!("{file}:{len}"));
        // The cursor is an exclusive byte offset. Appends cannot move an older page.
        let start = end.saturating_sub(2 * 1024 * 1024);
        let mut file = fs::File::open(dir.join(name))?;
        file.seek(SeekFrom::Start(start))?;
        let mut bytes = vec![0; (end - start) as usize];
        file.read_exact(&mut bytes)?;
        let mut position = end;
        let needle = self.contains.map(|s| s.to_lowercase());
        let mut returned = 0;
        for line in bytes.split_inclusive(|b| *b == b'\n').rev() {
            let offset = position;
            position -= line.len() as u64;
            if position == start && start != 0 {
                if offset == end {
                    page.skipped += 1;
                    page.next_cursor = Some(format!("{name}:{start}"));
                } else {
                    page.next_cursor = Some(format!("{name}:{offset}"));
                }
                break;
            }
            if page.items.len() >= limit || returned >= 128 * 1024 {
                page.next_cursor = Some(format!("{name}:{offset}"));
                break;
            }
            if !line.ends_with(b"\n") {
                page.skipped += 1;
                continue;
            }
            let Ok(mut row) = serde_json::from_slice::<Entry>(line) else {
                page.skipped += 1;
                continue;
            };
            if self.since_ms.is_some_and(|t| row.time_unix_ms < t)
                || self
                    .source
                    .as_ref()
                    .is_some_and(|s| !s.eq_ignore_ascii_case(&row.source))
                || self
                    .level
                    .as_ref()
                    .is_some_and(|s| !s.eq_ignore_ascii_case(&row.level))
            {
                continue;
            }
            if sensitive(&row.message) {
                row.message = "[redacted]".into();
            }
            if needle
                .as_ref()
                .is_some_and(|s| !row.message.to_lowercase().contains(s))
            {
                continue;
            }
            if row.message.len() > 4096 {
                row.message.truncate(row.message.floor_char_boundary(4096));
                row.message.push('…');
            }
            returned += row.message.len();
            page.items.push(row);
        }
        Ok(page)
    }
}

#[test]
fn output_pages_survive_appends_and_skip_unrelated_files() -> io::Result<()> {
    use super::{Event, Journal};
    let dir = tempfile::tempdir()?;
    let root = dir.path();
    let journal = Journal::create(root, "hub")?;
    let write = |message| {
        journal.record(Event {
            source: "build+upload",
            level: "ERROR",
            message,
        })
    };
    write("Authorization: Bearer private")?;
    write("NackUninitializedTransfer")?;
    fs::write(root.join("unrelated.jsonl"), "ignore")?;
    fs::write(root.join("mcp-9999999999999-1.jsonl"), "ignore")?;
    let page = Query {
        limit: Some(1),
        ..Default::default()
    }
    .read_in(root)?;
    assert_eq!(page.items[0].message, "NackUninitializedTransfer");
    write("later")?;
    let next = Query {
        cursor: page.next_cursor,
        ..Default::default()
    }
    .read_in(root)?;
    assert_eq!(next.items.len(), 1);
    assert_eq!(next.items[0].message, "[redacted]");
    assert!(Query {
        cursor: Some("../unrelated:12".into()),
        ..Default::default()
    }
    .read_in(root)
    .is_err());
    Ok(())
}
