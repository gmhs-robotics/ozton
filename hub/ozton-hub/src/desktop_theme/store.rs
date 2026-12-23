//! On-demand TOML theme loader, file cache, and user theme persistence.
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
    time::SystemTime,
};

use serde::{Deserialize, Serialize};

use super::{
    colors::{parse_hex, PartialThemeColors, ThemeColors},
    Accent,
};

pub const OZTON_THEME_ID: &str = "ozton";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum VariantMode {
    Light,
    Dark,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ThemeVariant {
    pub id: String,
    pub label: String,
    pub mode: VariantMode,
    pub colors: ThemeColors,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThemeAccents {
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub light: BTreeMap<String, String>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub dark: BTreeMap<String, String>,
}

impl ThemeAccents {
    pub fn color_for(&self, is_light: bool, accent: Accent) -> Option<u32> {
        let map = if is_light { &self.light } else { &self.dark };
        map.get(accent.key()).and_then(|s| parse_hex(s).ok())
    }
}

/// Theme loaded from a `.toml` file (built-in or user-created).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ThemeDef {
    pub id: String,
    pub name: String,
    pub builtin: bool,
    pub default_light_variant: Option<String>,
    pub default_dark_variant: Option<String>,
    pub light: Option<ThemeColors>,
    pub dark: Option<ThemeColors>,
    pub accents: ThemeAccents,
    pub variants: Vec<ThemeVariant>,
    pub source_path: Option<PathBuf>,
}

#[derive(Deserialize)]
struct RawThemeFile {
    #[serde(default)]
    id: Option<String>,
    name: String,
    #[serde(default)]
    builtin: bool,
    #[serde(default)]
    default_light_variant: Option<String>,
    #[serde(default)]
    default_dark_variant: Option<String>,
    #[serde(default)]
    light: Option<PartialThemeColors>,
    #[serde(default)]
    dark: Option<PartialThemeColors>,
    #[serde(default)]
    accents: ThemeAccents,
    #[serde(default)]
    variants: BTreeMap<String, RawVariant>,
}

#[derive(Deserialize)]
struct RawVariant {
    #[serde(default)]
    label: Option<String>,
    mode: VariantMode,
    #[serde(flatten)]
    colors: PartialThemeColors,
}

#[derive(Serialize)]
struct SerializedThemeFile<'a> {
    id: &'a str,
    name: &'a str,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    builtin: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    default_light_variant: Option<&'a str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    default_dark_variant: Option<&'a str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    light: Option<PartialThemeColors>,
    #[serde(skip_serializing_if = "Option::is_none")]
    dark: Option<PartialThemeColors>,
    #[serde(skip_serializing_if = "is_accents_empty")]
    accents: &'a ThemeAccents,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    variants: BTreeMap<&'a str, SerializedVariant<'a>>,
}

#[derive(Serialize)]
struct SerializedVariant<'a> {
    label: &'a str,
    mode: VariantMode,
    #[serde(flatten)]
    colors: PartialThemeColors,
}

fn is_accents_empty(a: &ThemeAccents) -> bool {
    a.light.is_empty() && a.dark.is_empty()
}

impl ThemeDef {
    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("Theme name cannot be empty.".into());
        }
        if self.light.is_none() && self.dark.is_none() && self.variants.is_empty() {
            return Err("Theme must define [light], [dark], or at least one [variants.*].".into());
        }
        Ok(())
    }

    pub fn from_toml(
        raw: &str,
        fallback_id: Option<&str>,
        base_light: ThemeColors,
        base_dark: ThemeColors,
    ) -> Result<Self, String> {
        let parsed: RawThemeFile =
            toml::from_str(raw).map_err(|e| format!("Invalid theme TOML: {e}"))?;
        let name = parsed.name.trim().to_owned();
        if name.is_empty() {
            return Err("Theme TOML must include a non-empty `name`.".into());
        }
        let id_src = parsed
            .id
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .or(fallback_id)
            .unwrap_or(&name);
        let id = slugify_id(id_src);

        let light = parsed
            .light
            .as_ref()
            .map(|p| base_light.merge_partial(p))
            .transpose()?;
        let dark = parsed
            .dark
            .as_ref()
            .map(|p| base_dark.merge_partial(p))
            .transpose()?;

        let mut variants = Vec::new();
        for (var_id, var) in parsed.variants {
            let base = match var.mode {
                VariantMode::Light => base_light,
                VariantMode::Dark => base_dark,
            };
            let label = var
                .label
                .filter(|s| !s.trim().is_empty())
                .unwrap_or_else(|| var_id.clone());
            variants.push(ThemeVariant {
                id: var_id,
                label,
                mode: var.mode,
                colors: base.merge_partial(&var.colors)?,
            });
        }

        let def = Self {
            id,
            name,
            builtin: parsed.builtin,
            default_light_variant: parsed.default_light_variant,
            default_dark_variant: parsed.default_dark_variant,
            light,
            dark,
            accents: parsed.accents,
            variants,
            source_path: None,
        };
        def.validate()?;
        Ok(def)
    }

    pub fn to_toml(&self) -> Result<String, String> {
        let mut variants = BTreeMap::new();
        for var in &self.variants {
            variants.insert(
                var.id.as_str(),
                SerializedVariant {
                    label: &var.label,
                    mode: var.mode,
                    colors: var.colors.to_partial(),
                },
            );
        }
        let doc = SerializedThemeFile {
            id: &self.id,
            name: &self.name,
            builtin: self.builtin,
            default_light_variant: self.default_light_variant.as_deref(),
            default_dark_variant: self.default_dark_variant.as_deref(),
            light: self.light.map(ThemeColors::to_partial),
            dark: self.dark.map(ThemeColors::to_partial),
            accents: &self.accents,
            variants,
        };
        toml::to_string_pretty(&doc).map_err(|e| e.to_string())
    }

    pub fn light_variant(
        &self,
        preferred_id: Option<&str>,
    ) -> Option<(Option<&ThemeVariant>, ThemeColors)> {
        if let Some(id) = preferred_id {
            if let Some(v) = self
                .variants
                .iter()
                .find(|v| v.id == id && v.mode == VariantMode::Light)
            {
                return Some((Some(v), v.colors));
            }
        }
        if let Some(id) = self.default_light_variant.as_deref() {
            if let Some(v) = self
                .variants
                .iter()
                .find(|v| v.id == id && v.mode == VariantMode::Light)
            {
                return Some((Some(v), v.colors));
            }
        }
        if let Some(v) = self.variants.iter().find(|v| v.mode == VariantMode::Light) {
            return Some((Some(v), v.colors));
        }
        self.light.map(|c| (None, c))
    }

    pub fn dark_variant(
        &self,
        preferred_id: Option<&str>,
    ) -> Option<(Option<&ThemeVariant>, ThemeColors)> {
        if let Some(id) = preferred_id {
            if let Some(v) = self
                .variants
                .iter()
                .find(|v| v.id == id && v.mode == VariantMode::Dark)
            {
                return Some((Some(v), v.colors));
            }
        }
        if let Some(id) = self.default_dark_variant.as_deref() {
            if let Some(v) = self
                .variants
                .iter()
                .find(|v| v.id == id && v.mode == VariantMode::Dark)
            {
                return Some((Some(v), v.colors));
            }
        }
        if let Some(v) = self.variants.iter().find(|v| v.mode == VariantMode::Dark) {
            return Some((Some(v), v.colors));
        }
        self.dark.map(|c| (None, c))
    }

    pub fn resolve(
        &self,
        prefer_light: bool,
        accent: Accent,
        selected_variants: &BTreeMap<String, String>,
    ) -> (bool, ThemeColors) {
        let selected = selected_variants.get(&self.id).map(String::as_str);
        let (is_light, mut colors) = if prefer_light {
            if let Some((_, c)) = self.light_variant(selected) {
                (true, c)
            } else if let Some((_, c)) = self.dark_variant(selected) {
                (false, c)
            } else {
                (true, ThemeColors::fallback(true))
            }
        } else if let Some((_, c)) = self.dark_variant(selected) {
            (false, c)
        } else if let Some((_, c)) = self.light_variant(selected) {
            (true, c)
        } else {
            (false, ThemeColors::fallback(false))
        };
        if let Some(hex) = self.accents.color_for(is_light, accent) {
            colors.accent = hex;
        }
        (is_light, colors)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct FileStamp {
    modified: Option<SystemTime>,
    len: u64,
}

fn file_stamp(path: &Path) -> Option<FileStamp> {
    let meta = fs::metadata(path).ok()?;
    Some(FileStamp {
        modified: meta.modified().ok(),
        len: meta.len(),
    })
}

/// Discovers and lazily loads `.toml` themes from disk, caching by file timestamp.
#[derive(Default)]
pub struct ThemeCatalog {
    cache: BTreeMap<String, (PathBuf, FileStamp, ThemeDef)>,
    ordered_ids: Vec<String>,
    scanned: bool,
}

impl ThemeCatalog {
    pub fn user_dir() -> PathBuf {
        ozton_analysis::journal::settings_dir().join("themes")
    }

    pub fn builtin_dirs() -> Vec<PathBuf> {
        let mut dirs = Vec::new();
        if let Some(env_dir) = std::env::var_os("OZTON_THEMES_DIR") {
            dirs.push(PathBuf::from(env_dir));
        }
        if let Ok(exe) = std::env::current_exe() {
            if let Some(parent) = exe.parent().and_then(Path::parent) {
                dirs.push(parent.join("share/ozton-hub/themes"));
            }
        }
        dirs.push(PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/themes"
        )));
        dirs.push(PathBuf::from("themes"));
        dirs
    }

    fn base_colors(&mut self) -> (ThemeColors, ThemeColors) {
        if let Some(ozton) = self.load_by_id_uncached_fallback(OZTON_THEME_ID) {
            let light = ozton.light.unwrap_or_else(|| ThemeColors::fallback(true));
            let dark = ozton.dark.unwrap_or_else(|| ThemeColors::fallback(false));
            (light, dark)
        } else {
            (ThemeColors::fallback(true), ThemeColors::fallback(false))
        }
    }

    fn load_by_id_uncached_fallback(&mut self, id: &str) -> Option<ThemeDef> {
        let path = Self::find_theme_path(id)?;
        let raw = fs::read_to_string(&path).ok()?;
        let stem = path.file_stem().and_then(|s| s.to_str());
        let mut def = ThemeDef::from_toml(
            &raw,
            stem,
            ThemeColors::fallback(true),
            ThemeColors::fallback(false),
        )
        .ok()?;
        def.source_path = Some(path);
        Some(def)
    }

    fn find_theme_path(id: &str) -> Option<PathBuf> {
        let file = format!("{}.toml", slugify_id(id));
        let user = Self::user_dir().join(&file);
        if user.is_file() {
            return Some(user);
        }
        for dir in Self::builtin_dirs() {
            let candidate = dir.join(&file);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
        None
    }

    /// Loads only the requested theme file on demand (re-reads only if file changed on disk).
    pub fn get_or_load(&mut self, id: &str) -> Option<&ThemeDef> {
        let slug = slugify_id(id);
        let path = Self::find_theme_path(&slug)?;
        let stamp = file_stamp(&path)?;
        let needs_reload = match self.cache.get(&slug) {
            Some((cached_path, cached_stamp, _)) => cached_path != &path || *cached_stamp != stamp,
            None => true,
        };
        if needs_reload {
            let (base_light, base_dark) = if slug == OZTON_THEME_ID {
                (ThemeColors::fallback(true), ThemeColors::fallback(false))
            } else {
                self.base_colors()
            };
            let raw = fs::read_to_string(&path).ok()?;
            let mut def = ThemeDef::from_toml(&raw, Some(&slug), base_light, base_dark).ok()?;
            def.id = slug.clone();
            def.source_path = Some(path.clone());
            self.cache.insert(slug.clone(), (path, stamp, def));
        }
        self.cache.get(&slug).map(|(_, _, def)| def)
    }

    /// Scans built-in and user theme directories on demand for the Settings picker.
    pub fn list_all(&mut self) -> Vec<ThemeDef> {
        let (base_light, base_dark) = self.base_colors();
        let mut found: BTreeMap<String, PathBuf> = BTreeMap::new();
        // Built-ins first (user files with the same id override if placed explicitly).
        for dir in Self::builtin_dirs() {
            if let Ok(entries) = fs::read_dir(&dir) {
                for entry in entries.flatten() {
                    let path = entry.path();
                    if path.extension().and_then(|e| e.to_str()) == Some("toml") {
                        if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                            found.entry(slugify_id(stem)).or_insert(path);
                        }
                    }
                }
            }
        }
        if let Ok(entries) = fs::read_dir(Self::user_dir()) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().and_then(|e| e.to_str()) == Some("toml") {
                    if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                        found.insert(slugify_id(stem), path);
                    }
                }
            }
        }

        // Drop removed files from cache.
        self.cache.retain(|id, _| found.contains_key(id));
        for (id, path) in &found {
            let Some(stamp) = file_stamp(path) else {
                continue;
            };
            let needs_reload = match self.cache.get(id) {
                Some((cp, cs, _)) => cp != path || *cs != stamp,
                None => true,
            };
            if needs_reload {
                if let Ok(raw) = fs::read_to_string(path) {
                    if let Ok(mut def) = ThemeDef::from_toml(&raw, Some(id), base_light, base_dark)
                    {
                        def.id = id.clone();
                        def.source_path = Some(path.clone());
                        self.cache.insert(id.clone(), (path.clone(), stamp, def));
                    }
                }
            }
        }

        // Keep Ozton first, then other built-ins alphabetically, then user themes alphabetically.
        let mut items: Vec<ThemeDef> = self.cache.values().map(|(_, _, d)| d.clone()).collect();
        items.sort_by(|a, b| {
            let rank = |d: &ThemeDef| {
                if d.id == OZTON_THEME_ID {
                    0
                } else if d.builtin {
                    1
                } else {
                    2
                }
            };
            rank(a)
                .cmp(&rank(b))
                .then_with(|| a.name.to_lowercase().cmp(&b.name.to_lowercase()))
        });
        self.ordered_ids = items.iter().map(|d| d.id.clone()).collect();
        self.scanned = true;
        items
    }

    pub fn unique_id(&mut self, name: &str) -> String {
        let base = slugify_id(name);
        let exists = |candidate: &str| {
            candidate == OZTON_THEME_ID
                || Self::find_theme_path(candidate).is_some()
                || self.cache.contains_key(candidate)
        };
        if !exists(&base) {
            return base;
        }
        let mut n = 2usize;
        loop {
            let candidate = format!("{base}-{n}");
            if !exists(&candidate) {
                return candidate;
            }
            n += 1;
        }
    }

    pub fn save_user_theme(&mut self, mut theme: ThemeDef) -> Result<PathBuf, String> {
        theme.builtin = false;
        theme.validate()?;
        let dir = Self::user_dir();
        fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let path = dir.join(format!("{}.toml", slugify_id(&theme.id)));
        let content = theme.to_toml()?;
        let mut temp = tempfile::NamedTempFile::new_in(&dir).map_err(|e| e.to_string())?;
        std::io::Write::write_all(temp.as_file_mut(), content.as_bytes())
            .map_err(|e| e.to_string())?;
        temp.as_file().sync_all().map_err(|e| e.to_string())?;
        temp.persist(&path).map_err(|e| e.to_string())?;
        theme.source_path = Some(path.clone());
        if let Some(stamp) = file_stamp(&path) {
            self.cache
                .insert(theme.id.clone(), (path.clone(), stamp, theme));
        }
        Ok(path)
    }

    pub fn import_toml(&mut self, raw: &str) -> Result<ThemeDef, String> {
        let (base_light, base_dark) = self.base_colors();
        let mut def = ThemeDef::from_toml(raw, None, base_light, base_dark)?;
        def.builtin = false;
        def.id = self.unique_id(&def.id);
        self.save_user_theme(def.clone())?;
        Ok(def)
    }

    pub fn delete_user_theme(&mut self, id: &str) -> Result<(), String> {
        let slug = slugify_id(id);
        let path = Self::user_dir().join(format!("{slug}.toml"));
        if path.is_file() {
            fs::remove_file(&path).map_err(|e| e.to_string())?;
        }
        self.cache.remove(&slug);
        Ok(())
    }

    pub fn resolve(
        &mut self,
        theme_id: &str,
        prefer_light: bool,
        accent: Accent,
        selected_variants: &BTreeMap<String, String>,
    ) -> (bool, ThemeColors) {
        if let Some(def) = self.get_or_load(theme_id) {
            return def.resolve(prefer_light, accent, selected_variants);
        }
        if theme_id != OZTON_THEME_ID {
            if let Some(ozton) = self.get_or_load(OZTON_THEME_ID) {
                return ozton.resolve(prefer_light, accent, selected_variants);
            }
        }
        (prefer_light, ThemeColors::fallback(prefer_light))
    }

    pub fn base_pair(&mut self, accent: Accent) -> (ThemeColors, ThemeColors) {
        let (light, dark) = self.base_colors();
        let empty = BTreeMap::new();
        let (l, d) = if let Some(ozton) = self.get_or_load(OZTON_THEME_ID) {
            (
                ozton.resolve(true, accent, &empty).1,
                ozton.resolve(false, accent, &empty).1,
            )
        } else {
            (light, dark)
        };
        (l, d)
    }
}

pub fn slugify_id(name: &str) -> String {
    let mut slug = String::new();
    let mut last_dash = false;
    for ch in name.trim().chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            last_dash = false;
        } else if !last_dash && !slug.is_empty() {
            slug.push('-');
            last_dash = true;
        }
    }
    let slug = slug.trim_end_matches('-');
    if slug.is_empty() {
        "custom-theme".into()
    } else {
        slug.into()
    }
}
