//! V5 Controller

use core::ffi::CStr;

use ozton_simulator::protocol::btn;
pub use vex_sdk::{V5_ControllerId, V5_ControllerIndex, V5_ControllerStatus};

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexControllerGet(id: V5_ControllerId, index: V5_ControllerIndex) -> i32 {
    let idx = usize::from(id.0);
    if idx >= 2 {
        return 0;
    }
    let Ok(w) = world().lock() else {
        return 0;
    };
    let c = w.controllers[idx];
    if !c.connected {
        return 0;
    }
    match index {
        V5_ControllerIndex::Axis1 => i32::from(c.right_x),
        V5_ControllerIndex::Axis2 => i32::from(c.right_y),
        V5_ControllerIndex::Axis3 => i32::from(c.left_y),
        V5_ControllerIndex::Axis4 => i32::from(c.left_x),
        V5_ControllerIndex::ButtonL1 => i32::from((c.buttons & btn::L1) != 0),
        V5_ControllerIndex::ButtonL2 => i32::from((c.buttons & btn::L2) != 0),
        V5_ControllerIndex::ButtonR1 => i32::from((c.buttons & btn::R1) != 0),
        V5_ControllerIndex::ButtonR2 => i32::from((c.buttons & btn::R2) != 0),
        V5_ControllerIndex::ButtonUp => i32::from((c.buttons & btn::UP) != 0),
        V5_ControllerIndex::ButtonDown => i32::from((c.buttons & btn::DOWN) != 0),
        V5_ControllerIndex::ButtonLeft => i32::from((c.buttons & btn::LEFT) != 0),
        V5_ControllerIndex::ButtonRight => i32::from((c.buttons & btn::RIGHT) != 0),
        V5_ControllerIndex::ButtonX => i32::from((c.buttons & btn::X) != 0),
        V5_ControllerIndex::ButtonB => i32::from((c.buttons & btn::B) != 0),
        V5_ControllerIndex::ButtonY => i32::from((c.buttons & btn::Y) != 0),
        V5_ControllerIndex::ButtonA => i32::from((c.buttons & btn::A) != 0),
        V5_ControllerIndex::ButtonAll => i32::from(c.buttons),
        V5_ControllerIndex::BatteryCapacity | V5_ControllerIndex::BatteryLevel => 100,
        _ => 0,
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexControllerConnectionStatusGet(id: V5_ControllerId) -> V5_ControllerStatus {
    let idx = usize::from(id.0);
    if idx >= 2 {
        return V5_ControllerStatus::kV5ControllerOffline;
    }
    let Ok(w) = world().lock() else {
        return V5_ControllerStatus::kV5ControllerOffline;
    };
    if w.controllers[idx].connected {
        V5_ControllerStatus::kV5ControllerVexnet
    } else {
        V5_ControllerStatus::kV5ControllerOffline
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexControllerTextSet(id: u32, line: u32, col: u32, buf: *const u8) -> u32 {
    let idx = id as usize;
    if idx >= 2 || buf.is_null() {
        return 0;
    }
    // SAFETY: caller passes a valid NUL-terminated C string pointer when non-null.
    let text = unsafe { CStr::from_ptr(buf.cast()) }
        .to_string_lossy()
        .into_owned();
    if let Ok(mut w) = world().lock() {
        let line_idx = line.saturating_sub(1).min(2) as usize;
        let col_idx = col as usize;
        let slot = &mut w.controller_lines[idx][line_idx];
        if col_idx == 0 {
            *slot = text;
        } else {
            let mut chars: Vec<char> = slot.chars().collect();
            if chars.len() < col_idx {
                chars.resize(col_idx, ' ');
            }
            chars.truncate(col_idx);
            let mut out: String = chars.into_iter().collect();
            out.push_str(&text);
            *slot = out;
        }
        1
    } else {
        0
    }
}
