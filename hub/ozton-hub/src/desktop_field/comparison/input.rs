use std::sync::Arc;

use eframe::egui as eg;
use ozton_analysis::pose_comparison::Recording;

use super::super::{Source, Tab};
use crate::desktop_tasks::Loaded;

type Key = (u64, usize);

pub(super) struct Candidate<'a> {
    tab: &'a Tab,
    run: &'a Arc<Loaded>,
    index: usize,
    sources: &'a [String],
}

impl<'a> Candidate<'a> {
    pub(super) fn new(tab: &'a Tab) -> Option<Self> {
        let Source::Replay { run, index } = &tab.source else {
            return None;
        };
        let sources = run.pose_sources.get(*index)?;
        if sources.is_empty() {
            return None;
        }
        Some(Self {
            tab,
            run,
            index: *index,
            sources,
        })
    }

    fn key(&self) -> Key {
        (self.tab.id, self.index)
    }

    fn label(&self) -> String {
        format!("{} · Session {}", self.tab.title(), self.index + 1)
    }
}

#[derive(Clone, Default, PartialEq)]
pub(super) struct Side {
    selected: Option<Key>,
    source: String,
    pub(super) events: [Option<f64>; 2],
}

pub(super) struct Input {
    run: Arc<Loaded>,
    index: usize,
    path: String,
    source: String,
}

impl Input {
    pub(super) fn recording(&self) -> Recording<'_> {
        Recording {
            path: &self.path,
            session_index: self.index,
            session: &self.run.sessions[self.index],
            source: &self.source,
        }
    }
}

impl Side {
    pub(super) fn tab_id(&self) -> Option<u64> {
        self.selected.map(|(tab, _)| tab)
    }

    fn candidate<'a>(&self, candidates: &'a [Candidate<'_>]) -> Option<&'a Candidate<'a>> {
        candidates
            .iter()
            .find(|entry| Some(entry.key()) == self.selected)
    }

    pub(super) fn has_input(&self, candidates: &[Candidate<'_>]) -> bool {
        self.candidate(candidates).is_some()
    }

    pub(super) fn same_stream(&self, other: &Self, candidates: &[Candidate<'_>]) -> bool {
        self.source == other.source
            && self
                .candidate(candidates)
                .zip(other.candidate(candidates))
                .is_some_and(|(left, right)| {
                    left.run.path == right.run.path && left.index == right.index
                })
    }

    pub(super) fn input(&self, candidates: &[Candidate<'_>]) -> Option<Input> {
        let entry = self.candidate(candidates)?;
        Some(Input {
            run: Arc::clone(entry.run),
            index: entry.index,
            path: entry.run.path.to_string_lossy().into_owned(),
            source: self.source.clone(),
        })
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut eg::Ui,
        label: &str,
        candidates: &[Candidate<'_>],
        event_count: usize,
    ) {
        if self.candidate(candidates).is_none() {
            *self = Self::default();
        }
        let previous = self.selected;
        let text = self
            .candidate(candidates)
            .map_or_else(|| "Choose a recording".into(), Candidate::label);
        ui.push_id(label, |ui| {
            ui.strong(label);
            eg::ComboBox::from_label("Recording")
                .selected_text(text)
                .show_ui(ui, |ui| {
                    for entry in candidates {
                        ui.selectable_value(&mut self.selected, Some(entry.key()), entry.label())
                            .on_hover_text(entry.run.path.display().to_string());
                    }
                });
            let Some(entry) = self.candidate(candidates) else {
                return;
            };
            if previous != self.selected {
                self.events = [None; 2];
                self.source.clone_from(&entry.sources[0]);
            }
            eg::ComboBox::from_label("Pose source")
                .selected_text(source_label(&self.source))
                .show_ui(ui, |ui| {
                    for source in entry.sources {
                        ui.selectable_value(
                            &mut self.source,
                            source.to_owned(),
                            source_label(source),
                        );
                    }
                });
            for (index, event) in self.events[..event_count].iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("Event {}", index + 1));
                    let cursor = entry.tab.replay.t;
                    if ui.button(format!("Use cursor ({cursor:.3} s)")).clicked() {
                        *event = Some(cursor);
                    }
                    if let Some(seconds) = event {
                        ui.add(
                            eg::DragValue::new(seconds)
                                .speed(0.001)
                                .fixed_decimals(3)
                                .range(0.0..=entry.run.sessions[entry.index].duration)
                                .suffix(" s"),
                        );
                    } else {
                        ui.weak("Unmarked");
                    }
                });
            }
        });
    }
}

fn source_label(source: &str) -> String {
    match source {
        "robot" => "Robot".into(),
        "simulation" => "Simulation".into(),
        "fusion" => "Fused pose".into(),
        "camera" => "Camera".into(),
        _ => match source.split(':').collect::<Vec<_>>().as_slice() {
            ["camera", publisher, tag] => format!("Camera {publisher} · Tag {tag}"),
            ["camera", publisher] => format!("Camera {publisher}"),
            _ => source.into(),
        },
    }
}
