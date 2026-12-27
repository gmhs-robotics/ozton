//! A Derived Assembly Mirror can contain new instance IDs and no mate features.
//! Recover only an unambiguous, single-axis copy. The occurrence poses are
//! authoritative, including any difference in the initial hinge angle.
use std::collections::{HashMap, HashSet};

use crate::{assembly::*, math::*};

fn unique<T>(mut items: impl Iterator<Item = T>) -> Option<T> {
    let first = items.next()?;
    items.next().is_none().then_some(first)
}

fn same_stock(a: &AssemblyInstance, b: &AssemblyInstance) -> bool {
    let label = |p: &AssemblyInstance| {
        crate::clean_display_name(p.name.rsplit_once(" <").map_or(&*p.name, |(s, _)| s))
    };
    !a.name.is_empty()
        && label(a) == label(b)
        && a.configuration == b.configuration
        && a.instance_type == b.instance_type
}

fn inherit(
    root: &RootAssembly,
    source: (&str, &RootAssembly),
    target: (&str, &RootAssembly),
) -> Option<Vec<AssemblyFeature>> {
    let ((sid, seed), (tid, mirror)) = (source, target);
    if seed.instances.len() != mirror.instances.len()
        || seed
            .instances
            .iter()
            .chain(&mirror.instances)
            .any(|p| p.suppressed)
    {
        return None;
    }
    let pose = |parent: &str, id: &str| {
        root.occurrences
            .iter()
            .find(|o| !o.suppressed && o.path == [parent, id])
            .map(|o| o.transform)
    };
    let hinge = unique(
        seed.features
            .iter()
            .filter(|f| !f.suppressed && f.feature_data.mate_type == "REVOLUTE"),
    )?;
    let first = hinge.feature_data.mated_entities.first()?;
    let pilot = seed
        .instances
        .iter()
        .find(|p| first.mated_occurrence == [p.id.as_str()])?;
    let counterpart = unique(mirror.instances.iter().filter(|p| same_stock(pilot, p)))?;
    let a = pose(sid, &pilot.id)?;
    let b = pose(tid, &counterpart.id)?;
    let delta = sub(pos(b), pos(a));
    let cs = first.mated_cs.as_ref()?;
    let normal = unit(delta);
    // Require parallel, coaxial pilots on the mirror normal.
    if norm(delta) < 1e-6
        || [
            rot(a, crate::math::connector_axis(cs)),
            rot(a, Z),
            rot(b, Z),
        ]
        .iter()
        .any(|axis| dot(*axis, normal).abs() < 0.999999)
    {
        return None;
    }
    let anchor = point(a, cs.origin);
    let reflected = add(
        anchor,
        scale(
            normal,
            dot(sub(add(pos(a), pos(b)), scale(anchor, 2.)), normal),
        ),
    );
    let mut ids = HashMap::new();
    let mut used = HashSet::new();
    for item in &seed.instances {
        let offset = sub(pos(pose(sid, &item.id)?), anchor);
        let mut matches = mirror
            .instances
            .iter()
            .filter(|p| same_stock(item, p))
            .collect::<Vec<_>>();
        // Repeated hardware must match in both axial offset and radius, even
        // when the two mechanisms have rotated to different angles.
        if matches.len() > 1 {
            matches.retain(|p| {
                pose(tid, &p.id).is_some_and(|t| {
                    let other = sub(pos(t), reflected);
                    dot(add(offset, other), normal).abs() < 1e-5
                        && (norm(cross(offset, normal)) - norm(cross(other, normal))).abs() < 1e-5
                })
            });
        }
        let dst = unique(matches.into_iter())?;
        if !used.insert(&dst.id) {
            return None;
        }
        ids.insert(&item.id, &dst.id);
    }
    let remap = |path: &mut Vec<String>| {
        let [id] = path.as_mut_slice() else {
            return None;
        };
        *id = (*ids.get(id)?).clone();
        Some(())
    };
    let mut features = Vec::new();
    for mut feature in seed.features.iter().filter(|f| !f.suppressed).cloned() {
        let data = &mut feature.feature_data;
        if feature.feature_type != "mateGroup"
            && !matches!(data.mate_type.as_str(), "FASTENED" | "REVOLUTE")
        {
            return None;
        }
        for group in &mut data.mate_group_occurrences {
            let (GroupOccurrence::Path(path) | GroupOccurrence::Object { path }) = group;
            remap(path)?;
        }
        for entity in &mut data.mated_entities {
            remap(&mut entity.mated_occurrence)?;
            if data.mate_type == "REVOLUTE" {
                let inverse_pose = inverse(pose(tid, &entity.mated_occurrence[0])?);
                let cs = entity.mated_cs.as_mut()?;
                cs.origin = point(inverse_pose, reflected);
                cs.z_axis = rot(inverse_pose, normal);
            }
        }
        feature.id = format!("derived_{}", feature.id);
        features.push(feature);
    }
    Some(features)
}

pub(crate) fn resolve(
    doc: &OnshapeAssembly,
) -> (std::borrow::Cow<'_, OnshapeAssembly>, Vec<String>) {
    let root = &doc.root_assembly;
    let mut result = std::borrow::Cow::Borrowed(doc);
    let mut warnings = Vec::new();
    let subassemblies = root
        .instances
        .iter()
        .filter(|i| !i.suppressed)
        .filter_map(|i| {
            let (index, sub) = unique(doc.sub_assemblies.iter().enumerate().filter(|(_, s)| {
                crate::traversal::matches_definition(
                    i,
                    &s.document_id,
                    &s.element_id,
                    &s.configuration,
                )
            }))?;
            Some((index, (i.id.as_str(), sub)))
        })
        .collect::<Vec<_>>();
    for &(idx, target) in &subassemblies {
        let sub = target.1;
        if !sub.features.is_empty()
            || !sub
                .parametric_instances
                .iter()
                .any(|p| !p.suppressed && p.kind.eq_ignore_ascii_case("Derived Assembly Mirror"))
        {
            continue;
        }
        if let Some(features) = unique(
            subassemblies
                .iter()
                .filter_map(|&(_, seed)| inherit(root, seed, target)),
        ) && subassemblies.iter().filter(|(i, _)| *i == idx).count() == 1
        {
            result.to_mut().sub_assemblies[idx].features = features;
            warnings.push(format!(
                "Recovered single-axis mates for derived mirror {} from its matching assembly",
                target.0
            ));
        } else {
            warnings.push(format!(
                "No unique hinge correspondence for derived mirror {}",
                target.0
            ));
        }
    }
    (result, warnings)
}

#[cfg(test)]
mod tests;
