use std::{borrow::Cow, path::Path, sync::Arc};

use ozton_analysis::{
    log::Session,
    pose_comparison::{self, Recording},
};

use super::super::{tab::Data, Source, Tab};
use crate::Form;

type Key = (u64, usize);
type CandidateData<'a> = (Arc<Session>, &'a Path, usize, Cow<'a, [String]>);

pub(super) struct Candidate<'a> {
    tab: &'a Tab,
    session: Arc<Session>,
    path: &'a Path,
    index: usize,
    sources: Cow<'a, [String]>,
}

impl<'a> Candidate<'a> {
    pub(super) fn new(tab: &'a Tab) -> Option<Self> {
        let (session, path, index, sources) = match &tab.source {
            Source::Shared { .. } => return None,
            Source::Replay { run, index, .. } => (
                Arc::clone(run.sessions.get(*index)?),
                run.path.as_path(),
                *index,
                Cow::Borrowed(run.pose_sources.get(*index)?.as_slice()),
            ),
            Source::Usb(live) => Self::live(tab, live.capture_path()?)?,
            Source::Simulation(sim) => Self::live(tab, sim.capture_path()?)?,
            Source::Camera(_) if matches!(tab.data, Some(Data::Telemetry(_))) => {
                Self::live(tab, tab.recording_path()?)?
            }
            Source::Camera(_) => {
                let Data::Camera(camera) = tab.data.as_ref()? else {
                    return None;
                };
                let session = camera.recording_session()?;
                let sources = Cow::Owned(pose_comparison::sources(&session));
                (session, camera.recording_path()?, 0, sources)
            }
        };
        if sources.is_empty() {
            return None;
        }
        Some(Self {
            tab,
            session,
            path,
            index,
            sources,
        })
    }

    fn live(tab: &'a Tab, path: &'a Path) -> Option<CandidateData<'a>> {
        let Data::Telemetry(data) = tab.data.as_ref()? else {
            return None;
        };
        let session = Arc::clone(data.session.as_ref()?);
        let sources = Cow::Owned(pose_comparison::sources(&session));
        Some((session, path, 0, sources))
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
    session: Arc<Session>,
    index: usize,
    path: String,
    source: String,
}

impl Input {
    pub(super) fn recording(&self) -> Recording<'_> {
        Recording {
            path: &self.path,
            session_index: self.index,
            session: &self.session,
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
                .is_some_and(|(left, right)| left.path == right.path && left.index == right.index)
    }

    pub(super) fn input(&self, candidates: &[Candidate<'_>]) -> Option<Input> {
        let entry = self.candidate(candidates)?;
        Some(Input {
            session: Arc::clone(&entry.session),
            index: entry.index,
            path: entry.path.to_string_lossy().into_owned(),
            source: self.source.clone(),
        })
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut Form,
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
        ui.scope(label, |ui| {
            ui.strong(label);
            ui.menu(format!("{} · {}", "Recording", text), |ui| {
                for entry in candidates {
                    ui.choice(&mut self.selected, Some(entry.key()), entry.label());
                }
            });
            let Some(entry) = self.candidate(candidates) else {
                return;
            };
            if previous != self.selected {
                self.events = [None; 2];
                self.source.clone_from(&entry.sources[0]);
            }
            ui.menu(
                format!("{} · {}", "Pose source", source_label(&self.source)),
                |ui| {
                    for source in entry.sources.iter() {
                        ui.choice(&mut self.source, source.to_owned(), source_label(source));
                    }
                },
            );
            for (index, event) in self.events[..event_count].iter_mut().enumerate() {
                ui.row(|ui| {
                    ui.label(format!("Event {}", index + 1));
                    let cursor = entry.tab.replay.t;
                    if ui.button(format!("Use cursor ({cursor:.3} s)")) {
                        *event = Some(cursor);
                    }
                    if let Some(seconds) = event {
                        ui.number(seconds, Some(0.0..=entry.session.duration), " s");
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
        "truth" => "Ground truth".into(),
        "fusion" => "Fused pose".into(),
        "camera" => "Camera".into(),
        _ => match source.split(':').collect::<Vec<_>>().as_slice() {
            ["camera", publisher, tag] => format!("Camera {publisher} · Tag {tag}"),
            ["camera", publisher] => format!("Camera {publisher}"),
            _ => source.into(),
        },
    }
}
