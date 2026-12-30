//! Simulation job submission, sweeps, and competition field metadata.

mod catalog;
pub(crate) mod jobs;
pub(crate) mod sweep;

pub use catalog::fields;

#[derive(Default)]
pub struct Options {
    mode: Option<String>,
}

impl Options {
    pub(crate) fn parse(mode: Option<&str>) -> Result<Self, crate::WorkspaceError> {
        let mode = match mode {
            None | Some("auto") => None,
            Some(
                m @ ("auton" | "driver" | "match" | "disabled" | "coding_skills" | "driver_skills"),
            ) => Some(m.to_string()),
            _ => {
                return Err(
                    "Use auto, auton, driver, match, coding_skills, driver_skills or disabled"
                        .into(),
                );
            }
        };
        Ok(Self { mode })
    }
}
