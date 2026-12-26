use std::{
    collections::HashMap,
    ffi::{CStr, OsStr},
    fs::File,
    io,
    mem::MaybeUninit,
    path::{Component, Path},
    sync::{Mutex, MutexGuard, OnceLock},
};

use cap_fs_ext::{DirExt, FollowSymlinks, OpenOptionsFollowExt};
use cap_std::fs::{Dir, OpenOptions};

use crate::sim::launch::settings;

#[derive(Default)]
pub(super) struct Card {
    root: Option<Dir>,
    files: HashMap<usize, File>,
    last_handle: usize,
}

pub(super) fn card() -> MutexGuard<'static, Card> {
    static CARD: OnceLock<Mutex<Card>> = OnceLock::new();
    CARD.get_or_init(|| Mutex::new(Card::default()))
        .lock()
        .unwrap_or_else(|error| error.into_inner())
}

// Pin the selected directory itself, even if its mount path is later replaced.
fn root(path: &str) -> io::Result<Dir> {
    let mut options = File::options();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.custom_flags(libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC);
    }
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;

        use windows_sys::Win32::Storage::FileSystem::{
            FILE_FLAG_BACKUP_SEMANTICS, FILE_FLAG_OPEN_REPARSE_POINT,
        };
        options.custom_flags(FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT);
    }
    let file = options.open(path)?;
    if !file.metadata()?.is_dir() {
        return Err(io::ErrorKind::NotADirectory.into());
    }
    Ok(Dir::from_std_file(file))
}

fn components(path: &CStr) -> io::Result<Vec<&OsStr>> {
    let bytes = path.to_bytes();
    let bytes = bytes.strip_prefix(b"0:").unwrap_or(bytes);
    #[cfg(unix)]
    let path = {
        use std::os::unix::ffi::OsStrExt;
        Path::new(OsStr::from_bytes(bytes))
    };
    #[cfg(windows)]
    let path = {
        // A second drive prefix or an NTFS alternate data stream is not a V5 filename.
        if bytes.contains(&b':') {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        Path::new(std::str::from_utf8(bytes).map_err(|_| io::ErrorKind::InvalidInput)?)
    };
    let mut names = Vec::new();
    for part in path.components() {
        match part {
            Component::Normal(name) => names.push(name),
            Component::RootDir | Component::CurDir => (),
            _ => return Err(io::ErrorKind::InvalidInput.into()),
        }
    }
    Ok(names)
}

impl Card {
    pub(super) fn mount(&mut self) -> io::Result<()> {
        if self.root.is_none() {
            let path = settings()
                .get("OZTON_SIM_SD_DIRECTORY")
                .ok_or(io::ErrorKind::NotConnected)?;
            self.root = Some(root(path)?);
        }
        Ok(())
    }

    fn directory(&mut self, parts: &[&OsStr]) -> io::Result<Dir> {
        self.mount()?;
        let mut directory = self
            .root
            .as_ref()
            .ok_or(io::ErrorKind::NotConnected)?
            .try_clone()?;
        for name in parts {
            directory = directory.open_dir_nofollow(name)?;
        }
        Ok(directory)
    }

    pub(super) fn open_file(
        &mut self,
        path: &CStr,
        options: &mut OpenOptions,
        truncate: bool,
    ) -> io::Result<usize> {
        let parts = components(path)?;
        let (name, parents) = parts.split_last().ok_or(io::ErrorKind::InvalidInput)?;
        let parent = self.directory(parents)?;
        options.follow(FollowSymlinks::No);
        #[cfg(unix)]
        {
            use cap_fs_ext::OpenOptionsExt;
            options.custom_flags(libc::O_NONBLOCK).mode(0o644);
        }
        let file = parent.open_with(name, options)?.into_std();
        if !file.metadata()?.is_file() {
            return Err(io::ErrorKind::InvalidInput.into());
        }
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
        let parts = components(path)?;
        let Some((name, parents)) = parts.split_last() else {
            self.mount()?;
            return Ok(3);
        };
        let metadata = self.directory(parents)?.symlink_metadata(name)?;
        Ok(if metadata.is_file() {
            1
        } else if metadata.is_dir() {
            3
        } else {
            0
        })
    }

    pub(super) fn list(&mut self, path: &CStr, output: &mut [MaybeUninit<u8>]) -> io::Result<()> {
        let mut remaining = output;
        for entry in self.directory(&components(path)?)?.entries()? {
            let name = entry?.file_name();
            let name = name.as_encoded_bytes();
            if remaining.len() <= name.len() + 1 {
                return Err(io::ErrorKind::InvalidInput.into());
            }
            let (line, rest) = remaining.split_at_mut(name.len() + 1);
            for (slot, byte) in line.iter_mut().zip(name.iter().chain(b"\n").copied()) {
                slot.write(byte);
            }
            remaining = rest;
            remaining[0].write(0);
        }
        Ok(())
    }
}
