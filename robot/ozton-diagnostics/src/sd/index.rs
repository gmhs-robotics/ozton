//! Allocate a new run file and persist its high-water mark.

use std::{
    fs::{File, OpenOptions},
    io::{self, Read, Write},
    path::Path,
};

const INDEX: &str = "index.bin";
const BACKUP: &str = "index.bin.bak";

fn read_counter(path: &Path) -> io::Result<Option<u64>> {
    match File::open(path) {
        Ok(mut file) => {
            let mut bytes = [0; 8];
            file.read_exact(&mut bytes)?;
            if file.read(&mut [0])? != 0 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid SD log index",
                ));
            }
            Ok(Some(u64::from_le_bytes(bytes)))
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error),
    }
}

fn write_counter(path: &Path, highest: u64) -> io::Result<()> {
    let mut counter = File::create(path)?;
    counter.write_all(&highest.to_le_bytes())?;
    counter.sync_all()
}

pub(super) fn open_log(directory: &Path) -> io::Result<(String, File, Option<io::Error>)> {
    let index = directory.join(INDEX);
    let backup = directory.join(BACKUP);
    let primary = read_counter(&index);
    let mirror = read_counter(&backup);
    let primary_value = primary.as_ref().ok().and_then(|value| *value);
    let mirror_value = mirror.as_ref().ok().and_then(|value| *value);
    let primary_is_latest = primary_value >= mirror_value;
    let mut highest = match (primary, mirror) {
        (Ok(a), Ok(b)) => a.into_iter().chain(b).max().unwrap_or(0),
        (Ok(Some(value)), Err(_)) | (Err(_), Ok(Some(value))) => value,
        (Err(error), _) | (_, Err(error)) => return Err(error),
    };
    loop {
        highest = highest
            .checked_add(1)
            .ok_or_else(|| io::Error::other("SD log index exhausted"))?;
        let name = format!("{highest}.log");
        // VEXos checks create and create_new independently: create_new alone
        // rejects missing files. Set both, retaining the existing-file check.
        let mut file = match OpenOptions::new()
            .write(true)
            .create(true)
            .create_new(true)
            .truncate(true)
            .open(directory.join(&name))
        {
            Ok(file) => file,
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        };
        // Persist the session before advancing either counter. A numbered
        // file is never reused, even if publishing its reservation fails.
        file.write_all(super::FILE_HEADER)?;
        let mut source = Vec::new();
        ozton_log::Source::PhysicalHardware.encode(&mut source, 0)?;
        file.write_all(&source)?;
        file.sync_all()?;
        // Update the older or invalid copy first. Never risk the latest
        // valid counter until another copy has been written.
        let (first, second) = if primary_is_latest {
            (&backup, &index)
        } else {
            (&index, &backup)
        };
        let index_error = write_counter(first, highest)
            .and_then(|()| write_counter(second, highest))
            .err();
        return Ok((name, file, index_error));
    }
}
