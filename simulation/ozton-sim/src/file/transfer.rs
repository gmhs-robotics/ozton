//! Read, write, and position operations for open SD files.

use std::{
    ffi::c_char,
    io::{Seek, SeekFrom, Write},
    mem::MaybeUninit,
    slice,
};

use vex_sdk::{FIL, FRESULT};

use super::{card::card, mounted::result};

fn item_bytes(size: u32, count: u32) -> Option<usize> {
    (size as usize)
        .checked_mul(count as usize)
        .filter(|&bytes| bytes <= isize::MAX as usize)
}

/// # Safety
/// Buffer must be readable for size times count bytes.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileWrite(
    buffer: *mut c_char,
    size: u32,
    count: u32,
    file: *mut FIL,
) -> i32 {
    let Some(bytes) = item_bytes(size, count) else {
        return -1;
    };
    if bytes == 0 {
        return 0;
    }
    if buffer.is_null() {
        return -1;
    }
    // SAFETY: The SDK caller provides this readable buffer.
    let buffer = unsafe { slice::from_raw_parts(buffer.cast(), bytes) };
    card()
        .file(file.addr())
        .and_then(|file| file.write(buffer).ok())
        .and_then(|written| i32::try_from(written / size as usize).ok())
        .unwrap_or(-1)
}

/// # Safety
/// Buffer must be writable for size times count bytes.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexFileRead(
    buffer: *mut c_char,
    size: u32,
    count: u32,
    file: *mut FIL,
) -> i32 {
    let Some(bytes) = item_bytes(size, count) else {
        return -1;
    };
    if bytes == 0 {
        return 0;
    }
    if buffer.is_null() {
        return -1;
    }
    let mut card = card();
    let Some(file) = card.file(file.addr()) else {
        return -1;
    };
    // SAFETY: The SDK caller provides this writable buffer.
    let buffer = unsafe { slice::from_raw_parts_mut(buffer.cast::<MaybeUninit<u8>>(), bytes) };
    #[cfg(unix)]
    let read = rustix::io::read(file, buffer)
        .ok()
        .map(|(read, _)| read.len());
    #[cfg(windows)]
    let read = {
        use std::os::windows::io::AsRawHandle;

        use windows_sys::Win32::Storage::FileSystem::ReadFile;
        let Ok(len) = u32::try_from(bytes) else {
            return -1;
        };
        let mut count = 0;
        // SAFETY: the card owns the synchronous file handle for the duration
        // of the call. ReadFile initializes only the returned prefix.
        let ok = unsafe {
            ReadFile(
                file.as_raw_handle(),
                buffer.as_mut_ptr().cast(),
                len,
                &mut count,
                std::ptr::null_mut(),
            )
        };
        (ok != 0).then_some(count as usize)
    };
    read.and_then(|n| i32::try_from(n / size as usize).ok())
        .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileSize(file: *mut FIL) -> i32 {
    card()
        .file(file.addr())
        .and_then(|file| file.metadata().ok())
        .and_then(|meta| i32::try_from(meta.len()).ok())
        .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileTell(file: *mut FIL) -> i32 {
    card()
        .file(file.addr())
        .and_then(|file| file.stream_position().ok())
        .and_then(|pos| i32::try_from(pos).ok())
        .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileSeek(file: *mut FIL, offset: u32, whence: i32) -> FRESULT {
    let seek = match whence {
        0 => SeekFrom::Start(u64::from(offset)),
        1 => SeekFrom::Current(i64::from(offset)),
        2 => SeekFrom::End(i64::from(offset)),
        _ => return FRESULT::FR_INVALID_PARAMETER,
    };
    match card().file(file.addr()) {
        Some(file) => result(file.seek(seek).map(|_| ())),
        None => FRESULT::FR_INVALID_OBJECT,
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn vexFileSync(file: *mut FIL) {
    if let Some(file) = card().file(file.addr()) {
        let _ = file.sync_all();
    }
}
