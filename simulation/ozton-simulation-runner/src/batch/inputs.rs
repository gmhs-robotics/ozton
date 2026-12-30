use ozton_simulator::{behavior::Library, games::ProjectGame};

use super::*;

pub(super) struct Inputs {
    pub game: ProjectGame,
    pub mode: RunMode,
    pub profiles: Library,
    pub goals: BTreeMap<String, goal::Goal>,
}

impl Inputs {
    pub fn load(
        root: &Path,
        game: ProjectGame,
        profiles: Option<&Library>,
        labels: impl Iterator<Item = impl AsRef<str>>,
        read: impl Fn(&str) -> Option<String>,
    ) -> Result<Self, RunError> {
        let mode = RunMode::resolve(game, read)
            .map_err(|err| RunError::Sim(format!("Invalid OZTON_SIM_TIMING: {err}")))?;
        let profiles = match profiles {
            Some(p) => p.clone(),
            None => Library::load(root)?,
        };
        let mut goals = if matches!(mode, RunMode::Autonomous) {
            goal::Goal::read(root)?
        } else {
            BTreeMap::new()
        };
        let mut selected = BTreeMap::new();
        for label in labels {
            let label = label.as_ref();
            profiles.validate_route(label)?;
            if let Some(goal) = goals.remove(label) {
                goal.validate(label)?;
                selected.insert(label.to_owned(), goal);
            }
        }
        Ok(Self {
            game,
            mode,
            profiles,
            goals: selected,
        })
    }
}
