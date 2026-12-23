//! USB Serial Communication -> IPC bridge to Ozton Hub.

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexSerialWriteChar(channel: u32, c: u8) -> i32 {
    if channel == 1
        && let Ok(mut w) = world().lock()
    {
        w.ipc.push_serial_byte(c);
    }
    1
}

/// # Safety
///
/// - `data` must be a valid pointer to a buffer of length `data_len`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexSerialWriteBuffer(channel: u32, data: *const u8, data_len: u32) -> i32 {
    if data.is_null() || data_len == 0 {
        return 0;
    }
    // SAFETY: caller guarantees `data` is valid for `data_len` bytes.
    let slice = unsafe { core::slice::from_raw_parts(data, data_len as usize) };
    if channel == 1
        && let Ok(mut w) = world().lock()
    {
        w.ipc.push_serial_slice(slice);
        w.ipc.flush_serial();
    }
    data_len as i32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSerialReadChar(_channel: u32) -> i32 {
    -1
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSerialPeekChar(_channel: u32) -> i32 {
    -1
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSerialWriteFree(_channel: u32) -> i32 {
    4096
}

/// Transfer native diagnostics bytes over the simulator IPC transport.
///
/// # Safety
/// `data` points to `len` initialized bytes for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn oztonSimWriteOZLOG(data: *const u8, len: usize) -> i32 {
    // SAFETY: the caller supplies the initialized buffer and its size.
    let bytes = unsafe { core::slice::from_raw_parts(data, len) };
    if let Ok(mut w) = world().lock() {
        w.ipc.send_ozlog(bytes);
        len as i32
    } else {
        0
    }
}
