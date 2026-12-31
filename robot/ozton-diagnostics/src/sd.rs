//! Per-run VEX Brain telemetry with bounded staging and resumable writes.

use std::{
    collections::VecDeque,
    fs::File,
    io::{self, Write},
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
    },
};

use ozton_log::{FILE_HEADER, Value, encode};

mod index;

const BUFFER_BYTES: usize = 4 * 1024 * 1024;
#[cfg(target_os = "vexos")]
const RESERVED_BYTES: usize = 32 * 1024;

struct Pending {
    bytes: VecDeque<u8>,
    dropped_rows: u64,
    gap: Vec<u8>,
    file: Option<File>,
    probed: bool,
    prepared: bool,
}

static PENDING: Mutex<Pending> = Mutex::new(Pending {
    bytes: VecDeque::new(),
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
pub fn enable_at_startup(commit: Option<&str>) -> Option<io::Result<String>> {
    let Ok(mut pending) = PENDING.lock() else {
        return Some(Err(io::Error::other("SD log lock poisoned")));
    };
    if pending.probed {
        return None;
    }
    pending.probed = true;
    let result =
        index::open_log(std::path::Path::new(""), commit).map(|(name, file, index_error)| {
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
    pending.bytes.extend(frame);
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
        self.bytes.len()
    }

    fn write_chunk(&mut self, file: &mut impl Write, max_bytes: usize) -> io::Result<usize> {
        if self.dropped_rows != 0 {
            encode(
                &mut self.gap,
                "TELEMETRY_GAP",
                None,
                [("dropped_rows", Value::Unsigned(self.dropped_rows))],
            )?;
            if self.queued_bytes() + self.gap.len() <= BUFFER_BYTES {
                self.bytes.extend(&self.gap);
                self.dropped_rows = 0;
            }
        }
        let target = self.queued_bytes().min(max_bytes);
        let mut total_written = 0;
        while total_written < target {
            let remaining = target - total_written;
            let (front, _) = self.bytes.as_slices();
            let slice = &front[..front.len().min(remaining)];
            match file.write(slice) {
                Ok(0) => {
                    return Err(io::Error::new(
                        io::ErrorKind::WriteZero,
                        "SD write made no progress",
                    ));
                }
                Ok(written) => {
                    self.bytes.drain(..written);
                    total_written += written;
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
            }
        }
        Ok(total_written)
    }
}
