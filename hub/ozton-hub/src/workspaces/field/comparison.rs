mod input;
mod report;

use std::sync::mpsc;

use ozton_analysis::pose_comparison::{self, Alignment};
use serde_json::Value;

use self::input::{Candidate, Side};
use super::Tab;
use crate::Form;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Timing {
    #[default]
    OneEvent,
    TwoEvents,
    SharedClock,
}

impl Timing {
    fn label(self) -> &'static str {
        match self {
            Self::OneEvent => "One event",
            Self::TwoEvents => "Two events",
            Self::SharedClock => "Shared clock",
        }
    }

    fn event_count(self) -> usize {
        match self {
            Self::OneEvent => 1,
            Self::TwoEvents => 2,
            Self::SharedClock => 0,
        }
    }

    fn alignment(self, [left, right]: &[Side; 2]) -> Option<Alignment> {
        let [a, b] = left.events;
        let [c, d] = right.events;
        Some(match self {
            Self::OneEvent => Alignment::ElapsedOrigins {
                left_s: a?,
                right_s: c?,
            },
            Self::TwoEvents => Alignment::TwoEvents {
                left_s: [a?, b?],
                right_s: [c?, d?],
            },
            Self::SharedClock => Alignment::SharedClock,
        })
    }
}

type Outcome = Result<Value, crate::HubError>;

struct Work {
    receiver: mpsc::Receiver<Outcome>,
    sides: [Side; 2],
}

pub(super) struct Comparison {
    pub(super) open: bool,
    sides: [Side; 2],
    timing: Timing,
    max_gap_ms: u32,
    work: Option<Work>,
    outcome: Option<Outcome>,
}

impl Default for Comparison {
    fn default() -> Self {
        Self {
            open: false,
            sides: Default::default(),
            timing: Timing::default(),
            max_gap_ms: 200,
            work: None,
            outcome: None,
        }
    }
}

impl Comparison {
    pub(super) fn ui(&mut self, ui: &mut Form, tabs: &[Tab]) -> Option<(u64, f64)> {
        if !self.open {
            return None;
        }
        self.poll();
        let candidates: Vec<_> = tabs.iter().filter_map(Candidate::new).collect();
        if ui.button("Close comparison") {
            self.open = false;
        }
        self.contents(ui, &candidates)
    }
    fn poll(&mut self) {
        let Some(work) = &self.work else { return };
        let outcome = match work.receiver.try_recv() {
            Ok(outcome) => outcome,
            Err(mpsc::TryRecvError::Empty) => {
                return;
            }
            Err(mpsc::TryRecvError::Disconnected) => Err("Pose comparison stopped".into()),
        };
        self.outcome = (self.sides == work.sides).then_some(outcome);
        self.work = None;
    }

    fn contents(&mut self, ui: &mut Form, candidates: &[Candidate<'_>]) -> Option<(u64, f64)> {
        if candidates.is_empty() {
            self.sides = Default::default();
            self.outcome = None;
            ui.label("Open a replay with recorded robot poses to get started.");
            return None;
        }

        let previous = (self.timing, self.max_gap_ms, self.sides.clone());
        ui.enabled(self.work.is_none(), |ui| {
            self.timing_controls(ui);
            for (label, side) in ["Left", "Right"].into_iter().zip(&mut self.sides) {
                ui.separator();
                side.ui(ui, label, candidates, self.timing.event_count());
            }
            ui.separator();
            ui.row(|ui| {
                ui.label("Maximum interpolation gap");
                ui.number(&mut self.max_gap_ms, Some(1..=u32::MAX), " ms");
            });
        });
        if (self.timing, self.max_gap_ms, &self.sides) != (previous.0, previous.1, &previous.2) {
            self.outcome = None;
        }

        let [left, right] = &self.sides;
        let alignment = self.timing.alignment(&self.sides);
        let have_inputs = left.has_input(candidates) && right.has_input(candidates);
        let same_stream = have_inputs && left.same_stream(right, candidates);
        if same_stream {
            ui.label("Select two different pose streams.");
        }
        let can_compare = self.work.is_none() && have_inputs && !same_stream && alignment.is_some();
        if ui.enabled_action(can_compare, "Compare") {
            if let Some(((left, right), alignment)) = left
                .input(candidates)
                .zip(right.input(candidates))
                .zip(alignment)
            {
                let (sender, receiver) = mpsc::channel();
                let gap_s = f64::from(self.max_gap_ms) / 1_000.0;
                self.outcome = None;
                self.work = Some(Work {
                    receiver,
                    sides: self.sides.clone(),
                });
                std::thread::spawn(move || {
                    let outcome = pose_comparison::compare(
                        left.recording(),
                        right.recording(),
                        alignment,
                        gap_s,
                    );
                    if let Err(message) = &outcome {
                        crate::app::journal::event("WARN", "pose comparison", message.to_string());
                    }
                    let _ = sender.send(outcome.map_err(Into::into));
                });
            }
        }
        if self.work.is_some() {
            ui.weak("Working…");
        }
        match &self.outcome {
            Some(Ok(value)) => {
                let (side, time) = report::show(ui, value)?;
                Some((self.sides[side].tab_id()?, time))
            }
            Some(Err(message)) => {
                ui.colored_label(ui.p.red, message);
                None
            }
            None => None,
        }
    }

    fn timing_controls(&mut self, ui: &mut Form) {
        ui.menu(
            format!("{} · {}", "Time alignment", self.timing.label()),
            |ui| {
                for timing in [Timing::OneEvent, Timing::TwoEvents, Timing::SharedClock] {
                    ui.choice(&mut self.timing, timing, timing.label());
                }
            },
        );
        ui.label(match self.timing {
            Timing::OneEvent => {
                "Scrub each replay to the same observed event, then mark both times."
            }
            Timing::TwoEvents => {
                "Mark two corresponding events in order to account for clock drift."
            }
            Timing::SharedClock => "Use this when both streams declare the same clock instance.",
        });
    }
}
