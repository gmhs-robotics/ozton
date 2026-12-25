use ozton_sim_core::protocol::COMP_AUTONOMOUS;

use super::{SimWorld, stats};

impl SimWorld {
    pub(super) fn publish_telemetry(&mut self, now_ms: f64, finished: bool) {
        // Emit 60 Hz truth pose, pieces, and joints over IPC
        if finished || now_ms - self.last_truth_ms >= super::SCENE_INTERVAL.as_millis() as f64 {
            self.last_truth_ms = now_ms;
            let time_us = self.elapsed_us();
            let snap = self.physics.truth_snapshot(time_us, self.comp_status);
            self.ipc.send_truth(snap);
            if self.ipc.streams_scene() {
                self.ipc.send_bodies(&self.physics);
                self.ipc.send_pieces(&self.physics.wire_pieces());
                self.ipc.send_joints(&self.physics.wire_joints());
            }
        }

        // Scores carry measured fixture poses. Increase their rate during motion.
        let since_score = now_ms - self.last_score_ms;
        if finished
            || since_score >= 200.0
            || (since_score >= 33.0 && self.physics.field_in_motion())
        {
            self.last_score_ms = now_ms;
            let auton_phase = (self.comp_status & COMP_AUTONOMOUS) != 0;
            if let Some(score) = self.physics.evaluate_score(auton_phase) {
                self.ipc.send_score(&score);
            }
        }

        // Emit 5 Hz host resource usage and simulated power state.
        if self.ipc.streams_scene() && (finished || now_ms - self.last_stats_ms >= 200.0) {
            self.last_stats_ms = now_ms;
            let time_us = self.elapsed_us();
            let hw = self
                .profiler
                .sample(stats::real_wall_ns(), time_us, &self.physics);
            self.ipc.send_stats(&hw);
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
            self.ipc.send_display(&frame);
        }

        if self.verbose && now_ms - self.last_verbose_ms >= 500.0 {
            self.last_verbose_ms = now_ms;
            let c = &self.physics.chassis;
            let moved_pieces = self.physics.pieces.iter().filter(|p| p.moved).count();
            eprintln!(
                "[ozton-sim t={:.2}s mode=0x{:x}] pos=({:.3}, {:.3})m h={:.1}deg v_fwd={:.2}m/s omega={:.1}deg/s slip=({:.2},{:.2}) col={} moved_pieces={}",
                self.physics.sim_time_s,
                self.comp_status,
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
