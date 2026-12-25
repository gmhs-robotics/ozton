use std::{
    collections::HashMap,
    ffi::CStr,
    fs::File,
    io,
    mem::MaybeUninit,
    os::unix::ffi::OsStrExt,
    path::{Component, Path},
    sync::{Mutex, MutexGuard, OnceLock},
};

use rustix::{
    fd::OwnedFd,
    fs::{Dir, FileType, Mode, OFlags, fstat, open, openat},
};

use crate::sim::launch::settings;

#[derive(Default)]
pub(super) struct Card {
    root: Option<OwnedFd>,
    files: HashMap<usize, File>,
    last_handle: usize,
}

pub(super) fn card() -> MutexGuard<'static, Card> {
    static CARD: OnceLock<Mutex<Card>> = OnceLock::new();
    CARD.get_or_init(|| Mutex::new(Card::default()))
        .lock()
        .unwrap_or_else(|error| error.into_inner())
}

const DIRECTORY: OFlags = OFlags::RDONLY
    .union(OFlags::DIRECTORY)
    .union(OFlags::NOFOLLOW)
    .union(OFlags::CLOEXEC);

fn components(path: &CStr) -> impl Iterator<Item = Component<'_>> {
    let bytes = path.to_bytes();
    let bytes = bytes.strip_prefix(b"0:").unwrap_or(bytes);
    Path::new(std::ffi::OsStr::from_bytes(bytes))
        .components()
        .filter(|part| !matches!(part, Component::RootDir | Component::CurDir))
}

impl Card {
    pub(super) fn mount(&mut self) -> io::Result<()> {
        // Keep the opened directory as the root if the drive's mount path is replaced.
        if self.root.is_none() {
            let path = settings()
                .get("OZTON_SIM_SD_DIRECTORY")
                .ok_or(io::ErrorKind::NotConnected)?;
            self.root = Some(open(path, DIRECTORY, Mode::empty())?);
        }
        Ok(())
    }

    fn directory<'a>(&self, parts: impl Iterator<Item = Component<'a>>) -> io::Result<OwnedFd> {
        let root = self.root.as_ref().ok_or(io::ErrorKind::NotConnected)?;
        let mut fd = openat(root, ".", DIRECTORY, Mode::empty())?;
        for part in parts {
            let Component::Normal(name) = part else {
                return Err(io::ErrorKind::InvalidInput.into());
            };
            fd = openat(fd, name, DIRECTORY, Mode::empty())?;
        }
        Ok(fd)
    }

    fn entry(&self, path: &CStr, flags: OFlags) -> io::Result<OwnedFd> {
        let mut parts = components(path).peekable();
        let mut parents = Vec::new();
        while let Some(part) = parts.next() {
            if parts.peek().is_some() {
                parents.push(part);
            } else if let Component::Normal(name) = part {
                let parent = self.directory(parents.into_iter())?;
                return Ok(openat(
                    parent,
                    name,
                    flags | OFlags::NOFOLLOW | OFlags::CLOEXEC | OFlags::NONBLOCK,
                    Mode::RUSR | Mode::WUSR | Mode::RGRP | Mode::ROTH,
                )?);
            }
        }
        Err(io::ErrorKind::InvalidInput.into())
    }

    pub(super) fn open_file(
        &mut self,
        path: &CStr,
        flags: OFlags,
        truncate: bool,
    ) -> io::Result<usize> {
        self.mount()?;
        let fd = self.entry(path, flags)?;
        if FileType::from_raw_mode(fstat(&fd)?.st_mode) != FileType::RegularFile {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        let file = File::from(fd);
        if truncate {
            file.set_len(0)?;
        }
        self.last_handle = self
            .last_handle
            .checked_add(1)
            .ok_or(io::ErrorKind::Other)?;
        self.files.insert(self.last_handle, file);
        Ok(self.last_handle)
    }

    pub(super) fn file(&mut self, handle: usize) -> Option<&mut File> {
        self.files.get_mut(&handle)
    }

    pub(super) fn close(&mut self, handle: usize) {
        self.files.remove(&handle);
    }

    pub(super) fn status(&mut self, path: &CStr) -> io::Result<u32> {
        self.mount()?;
        if components(path).next().is_none() {
            return Ok(3);
        }
        let fd = self.entry(path, OFlags::RDONLY)?;
        Ok(match FileType::from_raw_mode(fstat(&fd)?.st_mode) {
            FileType::RegularFile => 1,
            FileType::Directory => 3,
            _ => 0,
        })
    }

    pub(super) fn list(&mut self, path: &CStr, output: &mut [MaybeUninit<u8>]) -> io::Result<()> {
        self.mount()?;
        let mut remaining = output;
        for entry in Dir::new(self.directory(components(path))?)? {
            let entry = entry?;
            let name = entry.file_name().to_bytes();
            if name == b"." || name == b".." {
                continue;
            }
            if remaining.len() <= name.len() + 1 {
                return Err(io::ErrorKind::InvalidInput.into());
            }
            let (line, rest) = remaining.split_at_mut(name.len() + 1);
            for (slot, byte) in line.iter_mut().zip(name.iter().copied().chain([b'\n'])) {
                slot.write(byte);
            }
            remaining = rest;
            remaining[0].write(0);
        }
        Ok(())
    }
}
