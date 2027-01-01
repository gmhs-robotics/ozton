//! Simulation job submission, sweeps, and competition field metadata.
use ozton_simulator::FieldRegistry;
use serde_json::{json, Value};
pub(crate) mod jobs;
pub(crate) mod sweep {
    use std::collections::BTreeMap;

    use ozton_simulation_runner::batch::MAX_SEEDS;
    use serde::{Deserialize, Serialize};

    use crate::WorkspaceError;

    pub type Parameters = BTreeMap<String, String>;

    #[derive(Deserialize, Serialize, schemars::JsonSchema)]
    #[serde(deny_unknown_fields)]
    pub struct Axis {
        pub env_var: String,
        pub min: f64,
        pub max: f64,
        pub steps: usize,
    }

    use ozton_simulation_runner::batch::jobs::validate_parameters as validate;

    pub fn expand(
        base: Parameters,
        mut explicit: Vec<Parameters>,
        axes: Vec<Axis>,
        limit: usize,
    ) -> Result<Vec<Parameters>, WorkspaceError> {
        validate(&base)?;
        if explicit.len() > limit || axes.len() > 32 {
            return Err("Too many candidates or axes".into());
        }
        let mut grid = Vec::new();
        if !axes.is_empty() {
            grid.push(Parameters::new());
        }
        for axis in axes {
            validate(&Parameters::from([(axis.env_var.clone(), String::new())]))?;
            if axis.steps == 0
                || axis.min > axis.max
                || !(axis.max - axis.min).is_finite()
                || grid.len().saturating_mul(axis.steps) > limit - explicit.len()
            {
                return Err(format!("Invalid axis range or sweep exceeds {MAX_SEEDS} runs").into());
            }
            let mut next = Vec::new();
            for map in grid {
                for i in 0..axis.steps {
                    let mut item = map.clone();
                    let f = if axis.steps == 1 {
                        0.5
                    } else {
                        i as f64 / (axis.steps - 1) as f64
                    };
                    if item
                        .insert(
                            axis.env_var.clone(),
                            (axis.min + (axis.max - axis.min) * f).to_string(),
                        )
                        .is_some()
                    {
                        return Err("Duplicate axis".into());
                    }
                    next.push(item);
                }
            }
            grid = next;
        }
        explicit.extend(grid);
        if explicit.is_empty() {
            explicit.push(Parameters::new());
        }
        explicit
            .into_iter()
            .map(|p| {
                let mut item = base.clone();
                item.extend(p);
                validate(&item)?;
                Ok(item)
            })
            .collect()
    }

    #[test]
    fn bounded_grid_and_parameters() {
        let axis = |steps| Axis {
            env_var: "OZTON_PARAM_X".into(),
            min: 0.,
            max: 1.,
            steps,
        };
        let grid = expand(Parameters::new(), vec![], vec![axis(3)], 3).unwrap();
        assert_eq!(grid[1]["OZTON_PARAM_X"], "0.5");
        assert!(expand(Parameters::new(), vec![], vec![axis(usize::MAX)], 3).is_err());
        assert!(validate(&Parameters::from([("PATH".into(), "/tmp".into())])).is_err());
    }
}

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

/// List competition layouts for Hub projects.
pub fn fields() -> Value {
    let entries: Vec<Value> = ozton_simulator::games::ids()
        .iter()
        .map(|&id| match FieldRegistry::resolve(id) {
            Ok((_, spec)) => json!({
                "id": id,
                "spec_id": spec.id,
                "name": spec.name,
                "mode": spec.mode,
                "half_extents_m": spec.half_extents_m,
                "goals": spec.goals.len(),
                "toggles": spec.toggles.len(),
                "pieces": spec.pieces.len(),
            }),
            Err(err) => json!({
                "id": id,
                "error": err.to_string(),
            }),
        })
        .collect();
    json!({
        "fields": entries,
    })
}
