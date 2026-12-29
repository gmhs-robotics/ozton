//! Resolve before viewport simplification. Never infer physics from an appearance.

use crate::texture::Surface;

#[derive(Clone, Copy, Debug)]
pub struct Finish {
    index: u16,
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
    /// Only valid for this build. Resolve to a name before saving a scene.
    pub fn index(self) -> u16 {
        self.index
    }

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
    pub fn by_index(&self, index: u16) -> Option<(&'static str, Finish)> {
        self.finishes.get(usize::from(index)).copied()
    }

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
        let Some(ids) = self.resolve(name, parents) else {
            return self.wheel_slots(name, colors);
        };
        if ids.len() != colors.len() {
            return None;
        }
        if ids.len() == 1 {
            return Some(ids.iter().map(|id| (*id).to_owned()).collect());
        }
        let mut remaining = ids.to_vec();
        // The same V5 motor SKU is exported with different cartridge colors.
        if let Some(slot) = remaining.iter_mut().find(|id| **id == "cartridge")
            && self.has_swatch("cartridge_blue", colors)
        {
            *slot = "cartridge_blue";
        }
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
    fn has_swatch(&self, id: &str, colors: &[u32]) -> bool {
        lookup(self.rules.swatches, id)
            .is_some_and(|swatches| colors.iter().any(|rgb| swatches.contains(rgb)))
    }

    fn wheel_slots(&self, name: &str, colors: &[u32]) -> Option<Vec<String>> {
        use ozton_onshape_import::vex_catalog::{
            Component, component_from_label, is_catalog_wheel,
        };
        if !matches!(component_from_label(name), Component::Wheel(..)) {
            return None;
        }
        if ozton_simulator::components::wheel::FlexWheel::is_family(name) && colors.len() == 1 {
            return Some(vec!["roller".into()]);
        }
        // Composite wheels can export one mesh per roller or several hub surfaces.
        if !is_catalog_wheel(name) {
            return None;
        }
        colors
            .iter()
            .map(|rgb| {
                ["hub", "roller"]
                    .into_iter()
                    .find(|id| self.has_swatch(id, &[*rgb]))
                    .map(String::from)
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
    let s = ozton_onshape_import::clean_display_name(raw).to_ascii_lowercase();
    if let Some((base, n)) = s.rsplit_once(" <")
        && n.strip_suffix('>')
            .is_some_and(|n| n.parse::<u32>().is_ok())
    {
        return base.into();
    }
    s
}
