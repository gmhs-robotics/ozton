//! An in-window chooser keeps gamepad focus inside Hub. Directory reads
//! never run on the render thread and leaving a folder cancels its task.
use std::path::{Path, PathBuf};

use super::*;

mod purpose;
pub(in crate::shell) use purpose::Purpose;
struct Entry {
    name: String,
    path: PathBuf,
    folder: bool,
}

pub(in crate::shell) struct Picker {
    purpose: Purpose,
    path: PathBuf,
    entries: Vec<Entry>,
    status: String,
    _loading: Task<()>,
}

fn list(path: &Path, purpose: &Purpose) -> std::io::Result<Vec<Entry>> {
    let mut entries = Vec::new();
    for entry in path.read_dir()? {
        let entry = entry?;
        let path = entry.path();
        let folder = path.is_dir();
        if folder || (purpose.accepts_file(&path) && path.is_file()) {
            entries.push(Entry {
                name: entry.file_name().to_string_lossy().into_owned(),
                path,
                folder,
            });
        }
    }
    entries.sort_by_cached_key(|entry| {
        (
            entry.name.starts_with('.'),
            !entry.folder,
            entry.name.to_lowercase(),
        )
    });
    if matches!(
        purpose,
        Purpose::Create | Purpose::MountSd(_) | Purpose::RunSdCard(_)
    ) || (*purpose == Purpose::Project && path.join("Cargo.toml").is_file())
    {
        entries.insert(
            0,
            Entry {
                name: if *purpose == Purpose::Project {
                    "Open this project"
                } else {
                    "Use this folder"
                }
                .into(),
                path: path.to_owned(),
                folder: false,
            },
        );
    }
    Ok(entries)
}

impl Hub {
    pub(in crate::shell) fn choose_path(&mut self, purpose: Purpose, cx: &mut Context<Self>) {
        let start = self
            .model
            .root()
            .map(Path::to_owned)
            .or_else(std::env::home_dir)
            .unwrap_or_else(|| PathBuf::from("."));
        self.browse_folder(start, purpose, cx);
    }

    fn browse_folder(&mut self, path: PathBuf, purpose: Purpose, cx: &mut Context<Self>) {
        let mut entries = Vec::new();
        if let Some(parent) = path.parent() {
            entries.push(Entry {
                name: "Parent folder".into(),
                path: parent.to_owned(),
                folder: true,
            });
        }
        let dir = path.clone();
        let filter = purpose.clone();
        let task = cx
            .background_executor()
            .spawn(async move { list(&dir, &filter) });
        let loading = cx.spawn(async move |hub, cx| {
            let result = task.await;
            _ = hub.update(cx, |hub, cx| {
                let Some(picker) = &mut hub.picker else {
                    return;
                };
                picker.status = match result {
                    Ok(rows) if rows.is_empty() => "No matching items".into(),
                    Ok(rows) => {
                        picker.entries.extend(rows);
                        String::new()
                    }
                    Err(error) => error.to_string(),
                };
                cx.notify();
            });
        });
        self.picker = Some(Picker {
            path,
            purpose,
            entries,
            status: "Reading folder…".into(),
            _loading: loading,
        });
        self.model.palette_open = true;
        self.palette = None;
        cx.notify();
    }
}

impl Picker {
    pub(super) fn file_actions(&self, mut palette: KitCommand, cx: &Context<Hub>) -> KitCommand {
        let label = format!("{}  ·  {}", self.purpose.title(), self.path.display());
        let mut group = CommandGroup::new().label(label);
        if !self.status.is_empty() {
            group = group.item(CommandItem::new().label(self.status.clone()).disabled(true));
        }
        for entry in &self.entries {
            let suffix = if entry.folder { "/" } else { "" };
            group = group.item(CommandItem::new().label(format!("{}{suffix}", entry.name)));
        }
        let owner = cx.weak_entity();
        let offset = usize::from(!self.status.is_empty());
        palette = palette
            .filterable(true)
            .placeholder("Filter this folder…")
            .aria_label(self.purpose.title())
            .group(group);
        palette.on_confirm(move |index, w, cx| {
            _ = owner.update(cx, |hub, cx| {
                let Some(picker) = &hub.picker else { return };
                let Some(row) = index
                    .row
                    .checked_sub(offset)
                    .and_then(|i| picker.entries.get(i))
                else {
                    return;
                };
                let purpose = picker.purpose.clone();
                let path = row.path.clone();
                if row.folder {
                    hub.browse_folder(path, purpose, cx);
                    return;
                }
                purpose.select(path, hub, w, cx);
            });
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{list, Purpose};

    #[test]
    fn chooser_keeps_folders_and_filters_non_recordings() {
        let temp = tempfile::tempdir().unwrap();
        let dir = temp.path();
        std::fs::create_dir(dir.join("Projects")).unwrap();
        for file in ["Cargo.toml", "test.LOG", "test.log.bak"] {
            std::fs::write(dir.join(file), "").unwrap();
        }
        let projects = list(dir, &Purpose::Project).unwrap();
        assert_eq!(projects.len(), 2);
        assert_eq!(projects[0].path, dir);
        assert!(!projects[0].folder);
        let recordings = list(dir, &Purpose::Recording).unwrap();
        assert_eq!(recordings.len(), 2);
        assert!(recordings[0].folder);
        assert_eq!(recordings[1].name, "test.LOG");
        let compare = Purpose::Compare(Some(dir.join("test.LOG")));
        assert_eq!(list(dir, &compare).unwrap().len(), 1);
        let sd = list(dir, &Purpose::MountSd(1)).unwrap();
        assert_eq!(sd[0].name, "Use this folder");
        assert!(list(&dir.join("missing"), &Purpose::Create).is_err());
    }
}
