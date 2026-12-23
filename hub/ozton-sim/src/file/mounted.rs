use std::{
    ffi::{CStr, c_char},
    io::{self, Seek, SeekFrom},
    mem::MaybeUninit,
    ptr, slice,
};

use rustix::fs::OFlags;
pub use vex_sdk::{FIL, FRESULT};

use super::card::card;

pub(super) fn result(result: io::Result<()>) -> FRESULT {
    match result.map_err(|error| error.kind()) {
        Ok(()) => FRESULT::FR_OK,
        Err(io::ErrorKind::NotFound) => FRESULT::FR_NO_FILE,
        Err(io::ErrorKind::NotConnected) => FRESULT::FR_NOT_READY,
        Err(io::ErrorKind::PermissionDenied) => FRESULT::FR_DENIED,
        Err(io::ErrorKind::InvalidInput) => FRESULT::FR_INVALID_PARAMETER,
        Err(_) => FRESULT::FR_DISK_ERR,
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileMountSD() -> FRESULT {
    if card().mount().is_ok() {
        FRESULT::FR_OK
    } else {
        FRESULT::FR_NOT_READY
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileDriveStatus(drive: u32) -> bool {
    drive == 0 && vexFileMountSD() == FRESULT::FR_OK
}

/// # Safety
/// The path must be NUL-terminated and the buffer must be writable for len bytes.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileDirectoryGet(
    path: *const c_char,
    buffer: *mut c_char,
    len: u32,
) -> FRESULT {
    if path.is_null() || buffer.is_null() || len == 0 || len as usize > isize::MAX as usize {
        return FRESULT::FR_INVALID_PARAMETER;
    }
    // SAFETY: The SDK caller provides the C string and writable buffer.
    let (path, buffer) = unsafe {
        (
            CStr::from_ptr(path),
            slice::from_raw_parts_mut(buffer.cast::<MaybeUninit<u8>>(), len as usize),
        )
    };
    buffer[0].write(0);
    result(card().list(path, buffer))
}

fn open(path: &CStr, flags: OFlags, truncate: bool) -> *mut FIL {
    card()
        .open_file(path, flags, truncate)
        .map_or(ptr::null_mut(), ptr::without_provenance_mut)
}

/// # Safety
/// Filename and any non-null mode pointer must reference NUL-terminated strings.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileOpen(
    filename: *const c_char,
    mode: *const c_char,
) -> *mut FIL {
    if filename.is_null() {
        return ptr::null_mut();
    }
    // SAFETY: Null mode uses the SDK's default read behavior.
    let mode = if mode.is_null() {
        c""
    } else {
        unsafe { CStr::from_ptr(mode) }
    };
    let (flags, truncate) = match mode.to_bytes() {
        b"" | b"r" | b"rb" => (OFlags::RDONLY, false),
        b"r+" | b"r+b" | b"rb+" => (OFlags::RDWR, false),
        b"w" | b"wb" => (OFlags::WRONLY | OFlags::CREATE, true),
        b"w+" | b"w+b" | b"wb+" => (OFlags::RDWR | OFlags::CREATE, true),
        b"a" | b"ab" => (OFlags::WRONLY | OFlags::CREATE | OFlags::APPEND, false),
        b"a+" | b"a+b" | b"ab+" => (OFlags::RDWR | OFlags::CREATE | OFlags::APPEND, false),
        _ => return ptr::null_mut(),
    };
    // SAFETY: The SDK caller provides a NUL-terminated filename.
    open(unsafe { CStr::from_ptr(filename) }, flags, truncate)
}

/// # Safety
/// Filename must reference a NUL-terminated string.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileOpenWrite(filename: *const c_char) -> *mut FIL {
    if filename.is_null() {
        return ptr::null_mut();
    }
    // SAFETY: The SDK caller provides a NUL-terminated filename.
    let path = unsafe { CStr::from_ptr(filename) };
    let mut card = card();
    let Ok(id) = card.open_file(path, OFlags::WRONLY | OFlags::CREATE, false) else {
        return ptr::null_mut();
    };
    if card
        .file(id)
        .and_then(|f| f.seek(SeekFrom::End(0)).ok())
        .is_none()
    {
        card.close(id);
        return ptr::null_mut();
    }
    ptr::without_provenance_mut(id)
}

/// # Safety
/// Filename must reference a NUL-terminated string.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileOpenCreate(filename: *const c_char) -> *mut FIL {
    // SAFETY: The caller supplies the filename under the same contract.
    unsafe { vexFileOpen(filename, c"w".as_ptr()) }
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileClose(file: *mut FIL) {
    card().close(file.addr());
}

/// # Safety
/// Filename must reference a NUL-terminated string.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileStatus(filename: *const c_char) -> u32 {
    if filename.is_null() {
        return 0;
    }
    // SAFETY: The SDK caller provides a NUL-terminated filename.
    card()
        .status(unsafe { CStr::from_ptr(filename) })
        .unwrap_or_default()
}
