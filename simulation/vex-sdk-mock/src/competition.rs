//! Competition Control

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexCompetitionStatus() -> u32 {
    world().lock().map(|w| w.comp_status).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexCompetitionControl(data: u32) {
    if let Ok(mut w) = world().lock() {
        w.comp_status = data;
    }
}
