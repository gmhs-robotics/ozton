use std::sync::mpsc::{self, Receiver, TryRecvError};

use ozton_sim_opt::{run_parallel_batch, BatchReport, BatchRolloutConfig};

use super::{
    super::{Sim, SimMode},
    *,
};

pub(in crate::desktop_sim) struct Sweep {
    count: usize,
    seconds: f64,
    jitter_mm: f64,
    heading_deg: f64,
    running: Option<Receiver<Result<BatchReport, String>>>,
    report: Option<Result<BatchReport, String>>,
}
impl Default for Sweep {
    fn default() -> Self {
        Self {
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
    pub(in crate::desktop_sim) fn running(&self) -> bool {
        self.running.is_some()
    }
    pub(in crate::desktop_sim) fn poll(&mut self) -> Option<Result<&'static str, String>> {
        let result = match self.running.as_ref()?.try_recv() {
            Err(TryRecvError::Empty) => return None,
            Err(TryRecvError::Disconnected) => Err("Simulation worker stopped".into()),
            Ok(result) => result,
        };
        self.running = None;
        let notice = result
            .as_ref()
            .map(|_| "Behavior tests finished")
            .map_err(Clone::clone);
        self.report = Some(result);
        Some(notice)
    }
}
impl Sim {
    pub(in crate::desktop_sim) fn test_panel(
        &mut self,
        ui: &mut Form,
        root: &Path,
        field: &str,
        editor: &Editor,
    ) -> Option<PathBuf> {
        let mut replay = None;
        let ready = !self.running() && !self.building() && self.mode != SimMode::Disabled;
        let saved = !editor.dirty();
        let assigned = !editor.saved.assigned(&self.route).is_empty();
        let sweep = &mut self.behaviors.batch;
        if !assigned && !sweep.running() && sweep.report.is_none() {
            return None;
        }
        ui.card_section("Behavior tests", false, |ui| {
            if sweep.running() {
                ui.weak("Running headless simulations…");
                crate::desktop_feedback::progress(ui, 0., None);
                return;
            }
            if !saved || !assigned {
                ui.weak("Save and assign profiles before testing.")
            }
            let timing = (self.mode == SimMode::Match).then_some(self.practice.timing);
            ui.weak(format!(
                "{} · {} · {} · {} inventory",
                self.route,
                field,
                self.mode.env_name(),
                if self.behaviors.stress {
                    "stress"
                } else {
                    "regulation"
                }
            ));
            ui.number(&mut sweep.count, Some(1..=100), "seeds");
            let duration = if let Some(t) = timing {
                let length = [t.ready_s, t.autonomous_s, t.intermission_s, t.driver_s]
                    .into_iter()
                    .map(f64::from)
                    .sum::<f64>();
                ui.label(format!("{length} s match"));
                length
            } else {
                ui.number(&mut sweep.seconds, None, "s per run");
                sweep.seconds
            };
            ui.number(&mut sweep.jitter_mm, Some(0.0..=3600.), "± mm");
            ui.number(&mut sweep.heading_deg, Some(0.0..=180.), "± degrees");
            ui.weak("Uses route starts and consecutive seeds. Saves one replay per seed in runs.");
            let validation = ozton_sim_opt::batch::rollout_duration(duration);
            if let Err(err) = &validation {
                ui.weak(err.to_string())
            }
            if ui.enabled_action(
                saved && assigned && ready && validation.is_ok(),
                "Run tests",
            ) {
                let cfg = BatchRolloutConfig {
                    project_root: root.into(),
                    field_id: field.into(),
                    route: self.route.clone(),
                    seeds: (0..sweep.count)
                        .map(|i| self.seed.wrapping_add(i as u64))
                        .collect(),
                    duration_s: duration,
                    pose_jitter_m: sweep.jitter_mm / 1000.,
                    heading_jitter_rad: sweep.heading_deg.to_radians(),
                    workers: 0,
                    behavior_stress: self.behaviors.stress,
                    mode: Some(self.mode.env_name().into()),
                    timing,
                };
                let (tx, rx) = mpsc::channel();
                sweep.running = Some(rx);
                sweep.report = None;
                std::thread::spawn(move || {
                    let _ = tx.send(run_parallel_batch(&cfg).map_err(|e| e.to_string()));
                });
            }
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
                                if ui.button("Open replay") {
                                    replay = Some(log.clone())
                                }
                            }
                        });
                    }
                }
            }
        });
        replay
    }
}
