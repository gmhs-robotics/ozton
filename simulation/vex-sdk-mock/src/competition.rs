//! Competition Control

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexCompetitionStatus() -> u32 {
    world()
        .lock()
        .map(|w| w.physics.competition().flags)
        .unwrap_or(ozton_simulator::protocol::COMP_DISABLED)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexCompetitionControl(data: u32) {
    if let Ok(mut w) = world().lock() {
        w.switch(data);
    }
}
