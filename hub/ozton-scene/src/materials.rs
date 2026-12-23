//! Resolve before viewport simplification. Never infer physics from an appearance.
use std::{collections::BTreeMap, sync::OnceLock};

use serde::Deserialize;

use crate::texture::Surface;

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Finish {
    pub rgb: u32,
    pub rough: f32,
    #[serde(default)]
    pub metal: f32,
    #[serde(default = "opaque")]
    pub alpha: f32,
    #[serde(default)]
    pub surface: Surface,
    #[serde(default)]
    pub unlit: bool,
    #[serde(default)]
    pub transmission: f32,
    #[serde(default = "dielectric")]
    pub ior: f32,
}
fn opaque() -> f32 {
    1.0
}
fn dielectric() -> f32 {
    1.5
}
impl Finish {
    pub fn srgb(self) -> [f32; 4] {
        let [_, r, g, b] = self.rgb.to_be_bytes();
        [
            f32::from(r) / 255.,
            f32::from(g) / 255.,
            f32::from(b) / 255.,
            self.alpha,
        ]
    }
}

type Rules = BTreeMap<String, Vec<String>>;
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Ruleset {
    sku: Rules,
    alias: Rules,
    assembly: Rules,
    swatches: BTreeMap<String, Vec<u32>>,
}

pub struct Library {
    finishes: BTreeMap<String, Finish>,
    rules: Ruleset,
}
pub fn library() -> Result<&'static Library, String> {
    static LIBRARY: OnceLock<Result<Library, String>> = OnceLock::new();
    LIBRARY
        .get_or_init(Library::load)
        .as_ref()
        .map_err(Clone::clone)
}
impl Library {
    fn load() -> Result<Self, String> {
        let finishes: BTreeMap<String, Finish> =
            toml::from_str(include_str!("../../../assets/materials/catalog.toml"))
                .map_err(|e| e.to_string())?;
        let rules: Ruleset = toml::from_str(include_str!("../../../assets/parts/vex.toml"))
            .map_err(|e| e.to_string())?;
        for (name, f) in &finishes {
            if f.rgb > 0xffffff
                || !(1.0..=3.0).contains(&f.ior)
                || [f.rough, f.metal, f.alpha, f.transmission]
                    .iter()
                    .any(|v| !(0.0..=1.0).contains(v))
            {
                return Err(format!("Invalid material {name}"));
            }
        }
        for map in [&rules.sku, &rules.alias, &rules.assembly] {
            for ids in map.values() {
                for id in ids {
                    if ids.len() > 1 && !rules.swatches.contains_key(id) {
                        return Err(format!("Missing CAD swatch for {id}"));
                    }
                    if !finishes.contains_key(id) {
                        return Err(format!("Unknown material {id}"));
                    }
                }
            }
        }
        Ok(Self { finishes, rules })
    }
    pub fn get(&self, name: &str) -> Result<Finish, String> {
        self.finishes
            .get(name)
            .copied()
            .ok_or_else(|| format!("Unknown material {name}"))
    }
    /// Identify each surface inside the matched part even if CAD reorders primitives.
    pub(crate) fn slots(
        &self,
        name: &str,
        parents: &[String],
        colors: &[u32],
    ) -> Option<Vec<String>> {
        let ids = self.resolve(name, parents)?;
        if ids.len() != colors.len() {
            return None;
        }
        if ids.len() == 1 {
            return Some(ids.to_vec());
        }
        let mut remaining = ids.to_vec();
        colors
            .iter()
            .map(|rgb| {
                let mut candidates = remaining
                    .iter()
                    .enumerate()
                    .filter(|(_, id)| self.rules.swatches[*id].contains(rgb));
                let (i, first) = candidates.next()?;
                if candidates.any(|(_, id)| id != first) {
                    return None;
                }
                Some(remaining.swap_remove(i))
            })
            .collect()
    }
    fn resolve(&self, name: &str, parents: &[String]) -> Option<&[String]> {
        let name = clean(name);
        let sku = name
            .split(|c: char| !c.is_ascii_digit() && c != '-')
            .find_map(|s| self.rules.sku.get(s));
        let label = name
            .rsplit_once(" (")
            .filter(|(_, id)| id.contains('-') && id.ends_with(')'))
            .map_or(name.as_str(), |(part, _)| part);
        sku.or_else(|| self.rules.alias.get(label))
            .or_else(|| {
                parents
                    .iter()
                    .rev()
                    .find_map(|p| self.rules.assembly.get(&format!("{}/{}", clean(p), label)))
            })
            .map(Vec::as_slice)
    }
}
fn clean(raw: &str) -> String {
    let s = ozton_sim_onshape::clean_display_name(raw).to_ascii_lowercase();
    if let Some((base, n)) = s.rsplit_once(" <")
        && n.strip_suffix('>')
            .is_some_and(|n| n.parse::<u32>().is_ok())
    {
        return base.into();
    }
    s
}
