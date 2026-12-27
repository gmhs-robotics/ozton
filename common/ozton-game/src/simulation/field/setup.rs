//! A reusable physical setup around an existing competition layout and its scoring rules.
use ozton_physics::rng::SimRng;

use super::*;
use crate::catalog::field;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tile {
    pub min_m: [f64; 2],
    pub max_m: [f64; 2],
    pub grip_scale: f64,
}
#[derive(Debug, Deserialize)]
#[serde(from = "PieceMaterialInput")]
pub struct PieceMaterial {
    pub material: crate::simulation::ContactMaterial,
    pub restitution: f64,
}

impl Default for PieceMaterial {
    fn default() -> Self {
        Self {
            material: crate::simulation::surfaces::GAME_PIECE,
            restitution: field::PIECE_RESTITUTION,
        }
    }
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct PieceMaterialInput {
    material: crate::simulation::ContactMaterial,
    restitution: f64,
    #[serde(rename = "friction")]
    _old_friction: Option<serde::de::IgnoredAny>,
}

impl Default for PieceMaterialInput {
    fn default() -> Self {
        let PieceMaterial {
            material,
            restitution,
        } = PieceMaterial::default();
        Self {
            material,
            restitution,
            _old_friction: None,
        }
    }
}

impl From<PieceMaterialInput> for PieceMaterial {
    fn from(input: PieceMaterialInput) -> Self {
        Self {
            material: input.material,
            restitution: input.restitution,
        }
    }
}

#[derive(Default, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FieldComponents {
    pub tiles: Vec<Tile>,
    pub pieces: PieceMaterial,
    /// Half width of the independent uniform placement error along each axis.
    pub placement_jitter_m: f64,
}

impl FieldComponents {
    pub fn grip(&self, x: f64, y: f64) -> f64 {
        self.tiles
            .iter()
            .rev()
            .find(|t| t.min_m[0] <= x && x < t.max_m[0] && t.min_m[1] <= y && y < t.max_m[1])
            .map_or(1., |t| t.grip_scale)
    }

    pub fn place(&self, spec: &mut FieldSpec, seed: u64) {
        let d = self.placement_jitter_m;
        if d == 0. {
            return;
        }
        let mut rng = SimRng::new(seed);
        let offsets: Vec<_> = spec
            .pieces
            .iter()
            .map(|p| {
                if p.static_body {
                    [0.; 2]
                } else {
                    [rng.uniform(-d, d), rng.uniform(-d, d)]
                }
            })
            .collect();
        for (i, p) in spec.pieces.iter_mut().enumerate() {
            if p.static_body {
                continue;
            }
            let [dx, dy] = offsets.get(p.nested_in.unwrap_or(i)).unwrap_or(&offsets[i]);
            p.pos_m[0] += dx;
            p.pos_m[1] += dy;
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Setup {
    layout: String,
    components: FieldComponents,
}

impl Setup {
    pub fn resolve(
        self,
    ) -> Result<(Box<dyn CompetitionField>, FieldSpec), crate::simulation::GameError> {
        if !FieldRegistry::list_ids().contains(&self.layout.as_str()) {
            return Err(format!("expected a built-in layout, got {}", self.layout).into());
        }
        let c = self.components;
        if !c.placement_jitter_m.is_finite()
            || c.placement_jitter_m < 0.
            || !(0.0..=1.).contains(&c.pieces.restitution)
            || c.tiles.iter().any(|t| {
                !t.grip_scale.is_finite()
                    || t.grip_scale < 0.
                    || (0..2).any(|i| {
                        !t.min_m[i].is_finite()
                            || !t.max_m[i].is_finite()
                            || t.min_m[i] >= t.max_m[i]
                    })
            })
        {
            return Err("invalid field component dimensions or coefficients".into());
        }
        let (base, spec) = FieldRegistry::resolve(&self.layout)?;
        Ok((
            Box::new(ConfiguredField {
                base,
                components: c,
            }),
            spec,
        ))
    }
}

struct ConfiguredField {
    base: Box<dyn CompetitionField>,
    components: FieldComponents,
}
impl CompetitionField for ConfiguredField {
    fn id(&self) -> &str {
        self.base.id()
    }
    fn name(&self) -> &str {
        self.base.name()
    }
    fn default_alliance(&self, mode: MatchMode) -> Alliance {
        self.base.default_alliance(mode)
    }
    fn referee(&self) -> Option<Box<dyn judging::Referee>> {
        self.base.referee()
    }
    fn components(&self) -> Option<&FieldComponents> {
        Some(&self.components)
    }
    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        self.base.build_spec(mode)
    }
    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        toggles: &[DynamicToggleState],
        robots: &[RobotScorePose],
        auton_phase: bool,
    ) -> Option<ScoreRecord> {
        self.base
            .evaluate_score(spec, pieces, toggles, robots, auton_phase)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tile_boundaries_and_nested_placement_replay() -> Result<(), Box<dyn std::error::Error>> {
        let cfg: Setup = serde_json::from_str(
            r#"{"layout":"override_match","components":{"placement_jitter_m":0.005,"tiles":[{"min_m":[0,0],"max_m":[1,1],"grip_scale":0.6}]}}"#,
        )?;
        let (field, orig) = cfg.resolve()?;
        let c = field.components().ok_or("missing components")?;
        assert_eq!(c.grip(0., 0.), 0.6);
        assert_eq!(c.grip(0., 1.), 1.);
        let placed = |seed| {
            let mut s = orig.clone();
            c.place(&mut s, seed);
            s
        };
        let a = placed(4);
        assert_eq!(a, placed(4));
        assert_ne!(a, placed(5));
        for (i, p) in a.pieces.iter().enumerate() {
            if let Some(j) = p.nested_in {
                for k in 0..2 {
                    let delta = |s: &FieldSpec| s.pieces[i].pos_m[k] - s.pieces[j].pos_m[k];
                    assert!((delta(&a) - delta(&orig)).abs() < 1e-9);
                }
            }
        }
        Ok(())
    }
}
