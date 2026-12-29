use core::ffi::{VaList, c_char, c_int};

use super::{W, display, glyphs::TextStyle};

unsafe extern "C" {
    #[cfg_attr(target_env = "msvc", link_name = "ozton_sim_vsnprintf")]
    fn vsnprintf(
        output: *mut c_char,
        size: usize,
        format: *const c_char,
        args: VaList<'_>,
    ) -> c_int;
}

unsafe fn format_c_va(format: *const c_char, args: VaList<'_>) -> String {
    if format.is_null() {
        return String::new();
    }
    // A bounded buffer is sufficient for the contents of the LCD.
    let mut buffer = [0u8; 4096];
    let written = unsafe { vsnprintf(buffer.as_mut_ptr().cast(), buffer.len(), format, args) };
    if written < 0 {
        return String::new();
    }
    String::from_utf8_lossy(&buffer[..(written as usize).min(buffer.len() - 1)]).into_owned()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVPrintf(
    xpos: i32,
    ypos: i32,
    bOpaque: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        d.draw_text(xpos, ypos, bOpaque != 0, &text);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVString(
    nLineNumber: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (1, 3));
        d.draw_styled_text(
            4,
            nLineNumber.max(0).saturating_mul(20),
            true,
            &text,
            &style,
        );
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (1, 3));
        d.draw_styled_text(xpos, ypos, true, &text, &style);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVBigString(
    nLineNumber: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (2, 3));
        d.draw_styled_text(
            4,
            nLineNumber.max(0).saturating_mul(32),
            true,
            &text,
            &style,
        );
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVBigStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (2, 3));
        d.draw_styled_text(xpos, ypos, true, &text, &style);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVSmallStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("NotoMono_39pt", (1, 3));
        d.draw_styled_text(xpos, ypos, true, &text, &style);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVCenteredString(
    nLineNumber: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (1, 3));
        let w = style.width(&text);
        let x = ((W as i32 - w) / 2).max(0);
        d.draw_styled_text(
            x,
            nLineNumber.max(0).saturating_mul(20),
            true,
            &text,
            &style,
        );
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayVBigCenteredString(
    nLineNumber: i32,
    format: *const c_char,
    args: VaList<'_>,
) {
    let text = unsafe { format_c_va(format, args) };
    if let Ok(mut d) = display().lock() {
        let style = TextStyle::named("monospace", (2, 3));
        let w = style.width(&text);
        let x = ((W as i32 - w) / 2).max(0);
        d.draw_styled_text(
            x,
            nLineNumber.max(0).saturating_mul(32),
            true,
            &text,
            &style,
        );
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayPrintf(
    xpos: i32,
    ypos: i32,
    bOpaque: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVPrintf(xpos, ypos, bOpaque, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayString(nLineNumber: i32, format: *const c_char, args: ...) {
    unsafe { vexDisplayVString(nLineNumber, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVStringAt(xpos, ypos, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayBigString(nLineNumber: i32, format: *const c_char, args: ...) {
    unsafe { vexDisplayVBigString(nLineNumber, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayBigStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVBigStringAt(xpos, ypos, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplaySmallStringAt(
    xpos: i32,
    ypos: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVSmallStringAt(xpos, ypos, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayCenteredString(
    nLineNumber: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVCenteredString(nLineNumber, format, args) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayBigCenteredString(
    nLineNumber: i32,
    format: *const c_char,
    args: ...
) {
    unsafe { vexDisplayVBigCenteredString(nLineNumber, format, args) }
}
