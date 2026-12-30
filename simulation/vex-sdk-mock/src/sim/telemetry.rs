use ozton_simulator::{
    PhysicsWorld, WirePiece,
    protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, encode_display_rgb565},
    recording::SceneFrame,
};

use super::{SimWorld, ipc::IpcClient, stats};

impl IpcClient {
    pub(super) fn publish_scene(&mut self, physics: &PhysicsWorld, time_us: u64) {
        self.observe(SceneFrame::Truth(physics.truth_snapshot(time_us)));
        if self.streams_scene() {
            if self.streams_display() {
                match serde_json::to_vec(&physics.body_poses()) {
                    Ok(bytes) => self.observe(SceneFrame::Bodies(&bytes)),
                    Err(error) => return self.fail(error.into()),
                }
            }
            self.observe(SceneFrame::Pieces(&WirePiece::encode_batch(
                &physics.wire_pieces(),
            )));
            self.observe(SceneFrame::JointPositions(&physics.wire_joints()));
        }
    }
}

impl SimWorld {
    pub(super) fn publish_telemetry(&mut self, now_ms: f64, finished: bool) {
        // Publish field and referee state together on the transition tick.
        let transition = std::mem::take(&mut self.competition_dirty);
        if finished
            || transition
            || now_ms - self.last_truth_ms >= super::SCENE_INTERVAL.as_millis() as f64
        {
            self.last_truth_ms = now_ms;
            self.ipc.publish_scene(&self.physics, self.elapsed_us());
        }

        // Scores carry measured fixture poses. Increase their rate during motion.
        let since_score = now_ms - self.last_score_ms;
        if finished
            || transition
            || since_score >= 200.0
            || (since_score >= 33.0 && self.physics.field_in_motion())
        {
            self.last_score_ms = now_ms;
            if let Some(score) = self.physics.evaluate_score() {
                self.ipc.observe(SceneFrame::Score(score));
            }
        }

        // Keep resource updates responsive even when physics falls behind.
        if self.ipc.streams_scene() {
            let wall_ns = stats::real_wall_ns();
            if finished || self.stats_dirty || self.profiler.sample_due(wall_ns) {
                self.stats_dirty = false;
                let time_us = self.elapsed_us();
                let hw = self.profiler.sample(wall_ns, time_us, &self.physics);
                self.ipc.observe(SceneFrame::Hardware(hw));
            }
        }

        // Emit up to 30 Hz V5 Brain screen framebuffer updates when dirty (simulator-only IPC).
        if self.ipc.streams_display()
            && (finished || now_ms - self.last_display_ms >= 33.0)
            && let Some(frame) = crate::display::take_dirty_frame(
                self.elapsed_us(),
                self.physics.battery.capacity_pct(),
            )
        {
            self.last_display_ms = now_ms;
            self.ipc.observe(SceneFrame::Display(&encode_display_rgb565(
                DISPLAY_WIDTH,
                DISPLAY_LCD_HEIGHT,
                &frame,
            )));
        }

        if self.verbose && now_ms - self.last_verbose_ms >= 500.0 {
            self.last_verbose_ms = now_ms;
            let c = &self.physics.chassis;
            let moved_pieces = self.physics.pieces.iter().filter(|p| p.moved).count();
            eprintln!(
                "[ozton-sim t={:.2}s mode=0x{:x}] pos=({:.3}, {:.3})m h={:.1}deg v_fwd={:.2}m/s omega={:.1}deg/s slip=({:.2},{:.2}) col={} moved_pieces={}",
                self.physics.sim_time_s,
                self.physics.competition().flags,
                c.x_m,
                c.y_m,
                c.heading_rad.to_degrees(),
                c.v_fwd_mps,
                c.omega_radps.to_degrees(),
                c.slip_left_mps,
                c.slip_right_mps,
                c.colliding,
                moved_pieces,
            );
        }
    }
}
