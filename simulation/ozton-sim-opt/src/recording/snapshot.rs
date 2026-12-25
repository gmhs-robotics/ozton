use std::{io, time::Duration};

use ozton_log::{self, CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};
use ozton_sim_core::{
    TruthSnapshot,
    protocol::{COMP_AUTONOMOUS, COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD},
};

/// Encode the pose on every sample and competition status only on changes.
#[derive(Default)]
pub struct SnapshotEncoder {
    last_status: Option<CompetitionStatus>,
    status_packet: Vec<u8>,
}

impl SnapshotEncoder {
    pub fn encode(&mut self, out: &mut Vec<u8>, snapshot: &TruthSnapshot) -> io::Result<()> {
        super::encode_truth_frame(out, snapshot)?;
        let flags = snapshot.comp_status;
        let mode = if flags & COMP_DISABLED != 0 {
            CompetitionMode::Disabled
        } else if flags & COMP_AUTONOMOUS != 0 {
            CompetitionMode::Autonomous
        } else {
            CompetitionMode::DriverControl
        };
        let system = if flags & COMP_CONNECTED == 0 {
            CompetitionSystem::Disconnected
        } else if flags & COMP_SYSTEM_FIELD != 0 {
            CompetitionSystem::FieldControl
        } else {
            CompetitionSystem::CompetitionSwitch
        };
        let status = CompetitionStatus { mode, system };
        if self.last_status != Some(status) {
            ozton_log::encode_in(
                &mut self.status_packet,
                super::PHYSICS_STREAM,
                CompetitionStatus::KIND,
                Some(Duration::from_micros(snapshot.time_us)),
                status.fields(CompetitionSource::Simulation),
            )?;
            out.extend_from_slice(&self.status_packet);
            self.last_status = Some(status);
        }
        Ok(())
    }
}
