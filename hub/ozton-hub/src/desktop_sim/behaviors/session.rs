use std::time::{Duration, Instant};

use super::*;

#[derive(Default)]
pub(crate) struct Session {
    pub(in crate::desktop_sim) batch: batch::Sweep,
    pub stress: bool,
    trace: Option<PathBuf>,
    pub report: Report,
    last: Option<Instant>,
    length: u64,
    event_end: Option<usize>,
}
impl Session {
    pub(crate) fn batch_running(&self) -> bool {
        self.batch.running()
    }

    pub(in crate::desktop_sim) fn panel(
        &mut self,
        ui: &mut Form,
        editor: &mut Editor,
        route: &str,
        capture: Option<&Path>,
        locked: bool,
    ) {
        ui.card_section("Behavior profiles", false, |ui| {
            self.monitor(ui, capture);
            ui.strong(format!("Route · {route}"));
            ui.enabled(!locked, |ui| {
                ui.toggle(
                    &mut self.stress,
                    "Stress test · unlimited profile inventory",
                );
            });
            if self.stress {
                ui.colored_label(ui.p.danger, "Characterization only · scores are unofficial");
            }
            editor.assignment(ui, route, !locked);
            if ui.button("Open behavior editor") {
                editor.route = route.to_owned();
                editor.open_requested = true;
            }
            if editor.dirty() && ui.enabled_action(!self.batch.running(), "Save profiles") {
                if let Err(err) = editor.save() {
                    editor.notice = err;
                }
            }
            if !editor.notice.is_empty() {
                ui.label(&editor.notice)
            }
        });
    }
    fn monitor(&mut self, ui: &mut Form, capture: Option<&Path>) {
        self.refresh(capture);
        if self.length > 0 {
            ui.strong(format!(
                "{} releases · {} contacts · {} captures · {} failures",
                self.report.releases,
                self.report.contacts,
                self.report.captures,
                self.report.failures.len()
            ));
            let events = &self.report.events;
            const PAGE_SIZE: usize = 4;
            // Pin older pages to their event indices as new live events arrive.
            let end = self.event_end.unwrap_or(events.len()).min(events.len());
            let start = end.saturating_sub(PAGE_SIZE);
            for e in events[start..end].iter().rev() {
                ui.colored_label(
                    if e.kind == "failure" {
                        ui.p.danger
                    } else {
                        ui.p.text
                    },
                    format!("{:.2}s · {} {} · {}", e.time_s, e.node, e.kind, e.detail),
                );
            }
            if events.len() > PAGE_SIZE {
                ui.weak(format!("Events {}–{} of {}", start + 1, end, events.len()));
                ui.row(|ui| {
                    if ui.enabled_action(start > 0, "Older") {
                        self.event_end = Some(start);
                    }
                    if ui.enabled_action(end < events.len(), "Newer") {
                        let next = end + PAGE_SIZE;
                        self.event_end = (next < events.len()).then_some(next);
                    }
                    if self.event_end.is_some() && ui.button("Latest") {
                        self.event_end = None;
                    }
                });
            }
        }
    }
    pub(crate) fn refresh(&mut self, capture: Option<&Path>) {
        let path = capture.map(Trace::path);
        if self.trace != path {
            self.trace = path;
            self.event_end = None;
            self.report = Report::default();
            self.length = 0;
            self.last = None
        }
        if let Some(path) = self.trace.as_ref().filter(|_| {
            self.last
                .is_none_or(|t| t.elapsed() >= Duration::from_millis(200))
        }) {
            self.last = Some(Instant::now());
            if let Some(meta) = path.metadata().ok().filter(|m| m.len() != self.length) {
                if let Ok(report) = Report::read(path) {
                    if report.events.len() < self.report.events.len() {
                        self.event_end = None;
                    }
                    self.report = report;
                    self.length = meta.len();
                }
            }
        }
    }
}
