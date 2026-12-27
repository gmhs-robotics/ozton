//! Resolve before viewport simplification. Never infer physics from an appearance.

use crate::texture::Surface;

#[derive(Clone, Copy, Debug)]
pub struct Finish {
    pub rgb: u32,
    pub rough: f32,
    pub metal: f32,
    pub alpha: f32,
    pub surface: Surface,
    pub unlit: bool,
    pub transmission: f32,
    pub ior: f32,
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

type Rules = &'static [(&'static str, &'static [&'static str])];
struct Ruleset {
    sku: Rules,
    alias: Rules,
    assembly: Rules,
    swatches: &'static [(&'static str, &'static [u32])],
}

pub struct Library {
    finishes: &'static [(&'static str, Finish)],
    rules: Ruleset,
}

include!(concat!(env!("OUT_DIR"), "/finishes.rs"));

pub(crate) fn lookup<T: Copy>(table: &[(&str, T)], key: &str) -> Option<T> {
    let index = table.binary_search_by_key(&key, |entry| entry.0).ok()?;
    Some(table[index].1)
}

pub fn library() -> Result<&'static Library, crate::SceneError> {
    Ok(&LIBRARY)
}

impl Library {
    pub fn get(&self, name: &str) -> Result<Finish, crate::SceneError> {
        Ok(lookup(self.finishes, name).ok_or_else(|| format!("Unknown material {name}"))?)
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
            return Some(ids.iter().map(|id| (*id).to_owned()).collect());
        }
        let mut remaining = ids.to_vec();
        colors
            .iter()
            .map(|rgb| {
                let mut candidates = remaining.iter().enumerate().filter(|(_, id)| {
                    lookup(self.rules.swatches, id).is_some_and(|swatches| swatches.contains(rgb))
                });
                let (i, first) = candidates.next()?;
                if candidates.any(|(_, id)| id != first) {
                    return None;
                }
                Some(remaining.swap_remove(i).to_owned())
            })
            .collect()
    }
    fn resolve(&self, name: &str, parents: &[String]) -> Option<&[&str]> {
        let name = clean(name);
        let sku = name
            .split(|c: char| !c.is_ascii_digit() && c != '-')
            .find_map(|s| lookup(self.rules.sku, s));
        let label = name
            .rsplit_once(" (")
            .filter(|(_, id)| id.contains('-') && id.ends_with(')'))
            .map_or(name.as_str(), |(part, _)| part);
        sku.or_else(|| lookup(self.rules.alias, label)).or_else(|| {
            parents
                .iter()
                .rev()
                .find_map(|p| lookup(self.rules.assembly, &format!("{}/{}", clean(p), label)))
        })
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
