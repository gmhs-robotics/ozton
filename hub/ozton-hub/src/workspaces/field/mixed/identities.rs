//! Keep original names through a save, resolving collisions only when inputs
//! from independent recordings share names or a user reassigns a robot.
use std::collections::{BTreeMap, BTreeSet};

use ozton_workspace::capture::InputInfo;

#[derive(Default)]
pub(super) struct Identities {
    inputs: BTreeSet<(String, u64)>,
    entities: BTreeMap<u64, String>,
}

fn unique(name: &str, mut available: impl FnMut(&str) -> bool) -> String {
    let mut candidate = name.to_owned();
    let mut suffix = 2;
    while !available(&candidate) {
        candidate = format!("{name}-{suffix}");
        suffix += 1;
    }
    candidate
}

impl Identities {
    pub(super) fn assign(&mut self, info: &mut InputInfo, entity: u64) {
        info.id = unique(&info.id, |id| {
            self.inputs.insert((id.to_owned(), info.epoch))
        });
        if let Some(existing) = self.entities.get(&entity) {
            info.entity.clone_from(existing);
        } else {
            info.entity = unique(&info.entity, |id| {
                !self.entities.values().any(|name| name == id)
            });
            self.entities.insert(entity, info.entity.clone());
        }
    }
}

#[test]
fn preserve_epochs_and_associations_across_save_and_resolve_independent_collisions() {
    let mut names = Identities::default();
    let mut first = InputInfo::new("usb", "brain", None);
    let mut other = first.clone();
    let mut phone = InputInfo::new("phone", "camera", None);
    names.assign(&mut first, 10);
    assert_eq!(first.id, "usb");
    assert_eq!(first.entity, "brain");
    names.assign(&mut phone, 10);
    assert_eq!(phone.entity, first.entity);
    first.epoch = 1;
    names.assign(&mut first, 10);
    assert_eq!(first.id, "usb");
    names.assign(&mut other, 11);
    assert_ne!(other.id, first.id);
    assert_ne!(other.entity, first.entity);
}
