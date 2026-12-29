//! The process pool bounds threads. Advisory locks also cover independent headless hosts.
use std::{
    fs::{File, TryLockError},
    sync::LazyLock,
};

use super::*;

pub fn capacity() -> usize {
    static LIMIT: LazyLock<usize> = LazyLock::new(|| {
        let cpus = std::thread::available_parallelism()
            .map(usize::from)
            .unwrap_or(1);
        std::env::var("OZTON_SIM_WORKERS")
            .ok()
            .and_then(|s| s.parse::<usize>().ok())
            .filter(|&n| n > 0)
            .unwrap_or_else(|| cpus.saturating_sub(2).max(1))
            .min(MAX_SEEDS)
    });
    *LIMIT
}

pub(super) fn pool() -> Result<&'static rayon::ThreadPool, RunError> {
    static POOL: LazyLock<Result<rayon::ThreadPool, String>> = LazyLock::new(|| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(capacity())
            .thread_name(|i| format!("sim-worker-{i}"))
            .build()
            .map_err(|e| e.to_string())
    });
    POOL.as_ref().map_err(|e| RunError::Sim(e.clone()))
}

fn try_slot(dir: &Path, limit: usize) -> std::io::Result<Option<File>> {
    std::fs::create_dir_all(dir)?;
    for i in 0..limit {
        let file = File::options()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.join(format!("sim-{i}.lock")))?;
        match file.try_lock() {
            Ok(()) => return Ok(Some(file)),
            Err(TryLockError::WouldBlock) => continue,
            Err(TryLockError::Error(e)) => return Err(e),
        }
    }
    Ok(None)
}

/// Hold the returned guard until the interactive simulator exits.
pub fn try_worker() -> std::io::Result<Option<File>> {
    try_slot(&ozton_analysis::paths::runtime_dir(), capacity())
}

pub(super) fn acquire(cancel: &CancellationToken) -> Result<File, RunError> {
    loop {
        check(cancel)?;
        if let Some(file) = try_worker()? {
            return Ok(file);
        }
        std::thread::sleep(Duration::from_millis(25));
    }
}

#[test]
fn independent_callers_share_slots() -> std::io::Result<()> {
    let root = tempfile::tempdir()?;
    let a = try_slot(root.path(), 2)?;
    let b = try_slot(root.path(), 2)?;
    assert!(a.is_some() && b.is_some() && try_slot(root.path(), 2)?.is_none());
    drop(a);
    assert!(try_slot(root.path(), 2)?.is_some());
    Ok(())
}
