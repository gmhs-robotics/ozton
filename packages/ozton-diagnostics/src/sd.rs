//! Per-run VEX Brain telemetry with bounded staging and resumable writes.

use std::{
    fs::File,
    io::{self, Write},
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
    },
};

use crate::wire::{FILE_HEADER, Value, encode};

mod index;

const BUFFER_BYTES: usize = 4 * 1024 * 1024;
#[cfg(target_os = "vexos")]
const RESERVED_BYTES: usize = 32 * 1024;

struct Pending {
    bytes: Vec<u8>,
    head: usize,
    dropped_rows: u64,
    gap: Vec<u8>,
    file: Option<File>,
    probed: bool,
    prepared: bool,
}

static PENDING: Mutex<Pending> = Mutex::new(Pending {
    bytes: Vec::new(),
    head: 0,
    dropped_rows: 0,
    gap: Vec::new(),
    file: None,
    probed: false,
    prepared: false,
});
static ENABLED: AtomicBool = AtomicBool::new(false);

pub(crate) fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// Claim the startup writer and begin bounded in-memory recording before I/O.
pub fn prepare_startup() -> bool {
    let Ok(mut pending) = PENDING.lock() else {
        return false;
    };
    if pending.prepared {
        return false;
    }
    pending.prepared = true;
    ENABLED.store(true, Ordering::Relaxed);
    true
}

/// Open the card once, after device initialization has been polled.
pub fn enable_at_startup() -> Option<io::Result<String>> {
    let Ok(mut pending) = PENDING.lock() else {
        return Some(Err(io::Error::other("SD log lock poisoned")));
    };
    if pending.probed {
        return None;
    }
    pending.probed = true;
    let result = index::open_log(std::path::Path::new("")).map(|(name, file, index_error)| {
        if let Some(error) = index_error {
            eprintln!("SD index update failed for {name}: {error}; recording continues");
        }
        pending.file = Some(file);
        name
    });
    if result.is_ok() {
        let additional = BUFFER_BYTES.saturating_sub(pending.bytes.len());
        pending.bytes.reserve(additional);
    } else {
        ENABLED.store(false, Ordering::Relaxed);
        pending.bytes.clear();
        pending.head = 0;
    }
    Some(result)
}

#[cfg(target_os = "vexos")]
pub(crate) fn enqueue(frame: &[u8], priority: bool) {
    let Ok(mut pending) = PENDING.try_lock() else {
        return;
    };
    let limit = if priority {
        BUFFER_BYTES
    } else {
        BUFFER_BYTES - RESERVED_BYTES
    };
    if frame.is_empty() || pending.queued_bytes() + frame.len() > limit {
        pending.dropped_rows = pending.dropped_rows.saturating_add(1);
        return;
    }
    if pending.bytes.len() + frame.len() > limit {
        pending.compact();
    }
    pending.bytes.extend_from_slice(frame);
}

pub fn queued_bytes() -> usize {
    PENDING
        .try_lock()
        .map_or(BUFFER_BYTES, |pending| pending.queued_bytes())
}

pub fn under_pressure() -> bool {
    queued_bytes() >= BUFFER_BYTES / 2
}

pub fn flush() -> io::Result<()> {
    flush_chunk(usize::MAX, true).map(|_| ())
}

/// Submit a bounded chunk. On failure, resume at the precise byte offset the
/// SDK accepted, including when a write stops in the middle of a frame.
pub fn flush_chunk(max_bytes: usize, sync: bool) -> io::Result<usize> {
    let mut pending = PENDING
        .try_lock()
        .map_err(|_| io::Error::other("SD log buffer unavailable"))?;
    if !enabled() {
        return Err(io::Error::other("SD logging unavailable"));
    }
    if pending.queued_bytes() == 0 && pending.dropped_rows == 0 && !sync {
        return Ok(0);
    }
    let Some(mut file) = pending.file.take() else {
        return Err(io::Error::other("SD log not open"));
    };
    let result = pending.write_chunk(&mut file, max_bytes).and_then(|bytes| {
        if sync {
            file.sync_all()?;
        }
        Ok(bytes)
    });
    pending.file = Some(file);
    result
}

impl Pending {
    fn queued_bytes(&self) -> usize {
        self.bytes.len() - self.head
    }

    fn compact(&mut self) {
        let remaining = self.queued_bytes();
        self.bytes.copy_within(self.head.., 0);
        self.bytes.truncate(remaining);
        self.head = 0;
    }

    fn write_chunk(&mut self, file: &mut impl Write, max_bytes: usize) -> io::Result<usize> {
        if self.dropped_rows != 0 {
            encode(
                &mut self.gap,
                "SD_GAP",
                None,
                [("dropped_rows", Value::Unsigned(self.dropped_rows))],
            )?;
            if self.queued_bytes() + self.gap.len() <= BUFFER_BYTES {
                if self.bytes.len() + self.gap.len() > BUFFER_BYTES {
                    self.compact();
                }
                self.bytes.extend_from_slice(&self.gap);
                self.dropped_rows = 0;
            }
        }
        let len = self.queued_bytes().min(max_bytes);
        let end = self.head + len;
        while self.head < end {
            match file.write(&self.bytes[self.head..end]) {
                Ok(0) => {
                    return Err(io::Error::new(
                        io::ErrorKind::WriteZero,
                        "SD write made no progress",
                    ));
                }
                Ok(written) => self.head += written,
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
            }
        }
        if self.head == self.bytes.len() {
            self.bytes.clear();
            self.head = 0;
        } else if self.head >= 64 * 1024 && self.head >= self.bytes.len() / 2 {
            self.compact();
        }
        Ok(len)
    }
}
