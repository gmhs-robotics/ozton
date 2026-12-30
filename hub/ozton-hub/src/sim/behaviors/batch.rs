use std::sync::mpsc::{self, Receiver, TryRecvError};

use ozton_simulation_runner::{batch::jobs::Plan, BatchReport, BatchRolloutConfig};
use ozton_simulator::competition::MatchTiming;

use super::{
    super::{field_control, quality, Sim, SimMode},
    *,
};
use crate::shell::commands::Command;

pub(in crate::sim) struct Sweep {
    quality: Option<quality::Preset>,
    count: usize,
    seconds: f64,
    jitter_mm: f64,
    heading_deg: f64,
    running: Option<Receiver<Result<BatchReport, crate::HubError>>>,
    report: Option<Result<BatchReport, crate::HubError>>,
}
impl Default for Sweep {
    fn default() -> Self {
        Self {
            quality: None,
            count: 4,
            seconds: 60.,
            jitter_mm: 0.,
            heading_deg: 0.,
            running: None,
            report: None,
        }
    }
}
impl Sweep {
    pub(in crate::sim) fn running(&self) -> bool {
        self.running.is_some()
    }
    pub(in crate::sim) fn poll(&mut self) -> Option<Result<&'static str, crate::HubError>> {
        let result = match self.running.as_ref()?.try_recv() {
            Err(TryRecvError::Empty) => return None,
            Err(TryRecvError::Disconnected) => Err("Simulation worker stopped".into()),
            Ok(result) => result,
        };
        self.running = None;
        let notice = result
            .as_ref()
            .map(|_| "Behavior tests finished")
            .map_err(|e| crate::HubError::from(e.to_string()));
        self.report = Some(result);
        Some(notice)
    }
}
impl Sim {
    pub(in crate::sim) fn test_panel(&mut self, ui: &mut Form, id: u64, editor: &Editor) {
        let field = self.effective_field_id().to_owned();
        let ready = !self.running() && !self.building() && self.mode != SimMode::Disabled;
        let valid = editor.draft().validate_route(&self.route).is_ok();
        let assigned = !editor.draft().assigned(&self.route).is_empty();
        let sweep = &mut self.behaviors.batch;
        if !assigned && !sweep.running() && sweep.report.is_none() {
            return;
        }
        ui.card_section("Behavior tests", false, |ui| {
            if sweep.running() {
                ui.weak("Running headless simulations…");
                crate::app::feedback::progress(ui, 0., None);
                return;
            }
            if !valid || !assigned {
                ui.weak("Assign valid profiles to this route before testing.")
            }
            let timing = (self.mode == SimMode::Match).then_some(self.practice.timing);
            ui.weak(format!(
                "{} · {} · {}",
                self.route,
                field,
                self.mode.env_name()
            ));
            let presets = std::iter::once((None, "Session".into())).chain(
                quality::Preset::ALL
                    .into_iter()
                    .map(|q| (Some(q), q.name().to_owned())),
            );
            ui.select("Test physics", &mut sweep.quality, presets);
            ui.number(
                &mut sweep.count,
                Some(1..=ozton_simulation_runner::batch::MAX_SEEDS),
                "seeds",
            );
            let duration = if let Some(t) = timing {
                let length = match_duration(t);
                ui.label(format!("{length} s match"));
                length
            } else {
                ui.number(&mut sweep.seconds, None, "s per run");
                sweep.seconds
            };
            ui.number(&mut sweep.jitter_mm, Some(0.0..=3600.), "± mm");
            ui.number(&mut sweep.heading_deg, Some(0.0..=180.), "± degrees");
            ui.weak("Uses route starts and consecutive seeds. Saves one replay per seed in runs.");
            let validation = ozton_simulation_runner::batch::rollout_duration(duration);
            if let Err(err) = &validation {
                ui.weak(err.to_string())
            }
            ui.command_button(
                valid && assigned && ready && validation.is_ok(),
                false,
                "Run tests",
                field_control::session(id, field_control::SimulationCommand::RunBehaviorBatch),
            );
            let Some(report) = &sweep.report else { return };
            match report {
                Err(e) => ui.colored_label(ui.p.danger, e),
                Ok(r) => {
                    ui.strong(format!(
                        "{} of {} runs completed",
                        r.completed_runs, r.total_runs
                    ));
                    if let Some(rate) = r.success_rate {
                        ui.label(format!("{:.1}% passed", 100. * rate));
                    }
                    for o in &r.outcomes {
                        ui.scope(o.seed, |ui| {
                            ui.label(format!("Seed {}", o.seed));
                            if let Some(b) = &o.behavior {
                                ui.weak(format!(
                                    "{} releases · {} contacts · {} captures",
                                    b.releases, b.contacts, b.captures
                                ));
                            }
                            for e in o.failed_criteria.iter().chain(&o.stop_reason) {
                                ui.colored_label(ui.p.danger, e);
                            }
                            if let Some(log) = &o.log_path {
                                ui.command_button(
                                    true,
                                    false,
                                    "Open replay",
                                    Command::LoadRecording(log.clone()),
                                );
                            }
                        });
                    }
                }
            }
        });
    }

    pub(crate) fn can_run_behavior_batch(&self, editor: &Editor) -> bool {
        let timing = (self.mode == SimMode::Match).then_some(self.practice.timing);
        let duration = timing.map_or(self.behaviors.batch.seconds, match_duration);
        !self.running()
            && !self.building()
            && !self.behaviors.batch.running()
            && self.mode != SimMode::Disabled
            && !editor.draft().assigned(&self.route).is_empty()
            && editor.draft().validate_route(&self.route).is_ok()
            && ozton_simulation_runner::batch::rollout_duration(duration).is_ok()
    }

    pub(crate) fn run_behavior_batch(&mut self, root: &Path, editor: &Editor) -> bool {
        if !self.can_run_behavior_batch(editor) {
            return false;
        }

        let field_id = self.effective_field_id().to_owned();
        let timing = (self.mode == SimMode::Match).then_some(self.practice.timing);
        let start = self.launch_start();
        let selection = self.selection();
        let session_quality = self.fidelity();
        let sweep = &mut self.behaviors.batch;
        let duration_s = timing.map_or(sweep.seconds, match_duration);
        let cfg = BatchRolloutConfig {
            project_root: root.into(),
            field_id,
            route: self.route.clone(),
            seeds: (0..sweep.count)
                .map(|i| self.seed.wrapping_add(i as u64))
                .collect(),
            duration_s,
            pose_jitter_m: sweep.jitter_mm / 1000.,
            heading_jitter_rad: sweep.heading_deg.to_radians(),
            workers: 0,
            mode: Some(self.mode.env_name().into()),
            timing,
        };
        let profiles = editor.draft().clone();
        let mut fidelity = session_quality;
        if let Some(quality) = sweep.quality {
            fidelity.set_quality(quality);
        }
        let (tx, rx) = mpsc::channel();
        sweep.running = Some(rx);
        sweep.report = None;
        std::thread::spawn(move || {
            let mut plan = Plan::batch(cfg);
            plan.routes = vec![selection];
            plan.draft = Some((fidelity, start));
            let _ = tx.send(plan.wait(Some(&profiles)).map_err(Into::into));
        });
        true
    }
}

fn match_duration(timing: MatchTiming) -> f64 {
    [
        timing.ready_s,
        timing.autonomous_s,
        timing.intermission_s,
        timing.driver_s,
    ]
    .into_iter()
    .map(f64::from)
    .sum()
}
