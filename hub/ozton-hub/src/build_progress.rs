//! Progress shared by the simulator and firmware build panels.
use ozton_analysis::deploy::cargo_progress;

#[derive(Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Phase {
    #[default]
    Preparing,
    Compiling,
    Finished,
    Staged,
    Uploading,
}

#[derive(Default)]
pub(crate) struct BuildProgress {
    pub phase: Phase,
    artifacts: usize,
    units: Option<(u32, u32)>,
}

impl BuildProgress {
    pub fn observe(&mut self, line: &str) {
        let phase = if let Some(counts) = cargo_progress(line) {
            self.units = Some(counts);
            Phase::Compiling
        } else if line.starts_with("Cargo artifact: ") {
            self.artifacts += 1;
            Phase::Compiling
        } else if line.starts_with("Cargo build finished") {
            Phase::Finished
        } else if line.starts_with("Staged ") && line.contains("SHA-256") {
            Phase::Staged
        } else if line.starts_with("Uploading staged ") {
            Phase::Uploading
        } else {
            return;
        };
        // stdout and stderr can report the last few events in either order.
        self.phase = self.phase.max(phase);
    }

    pub fn fraction(&self) -> Option<f32> {
        let (done, total) = self.units?;
        (self.phase == Phase::Compiling).then_some(done as f32 / total as f32)
    }

    pub fn counts(&self) -> String {
        self.units.map_or_else(
            || match self.artifacts {
                1 => "1 artifact reported".to_owned(),
                count => format!("{count} artifacts reported"),
            },
            |(done, total)| format!("{done}/{total} units"),
        )
    }
}

#[test]
fn late_progress_cannot_reopen_a_finished_build() {
    let mut build = BuildProgress::default();
    build.observe("Cargo artifact: ozton");
    assert_eq!(build.counts(), "1 artifact reported");
    assert_eq!(build.fraction(), None);
    build.observe("Building [=>] 1/2: ozton");
    assert_eq!(build.fraction(), Some(0.5));
    build.observe("Cargo build finished");
    build.observe("Building [==] 2/2: ozton");
    assert!(build.phase == Phase::Finished);
    assert_eq!(build.fraction(), None);
}
