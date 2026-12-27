use super::{BTreeSet, Scene, resolve_pair};

pub(super) type JointParts = (String, usize, usize, usize);

#[derive(Debug, PartialEq, thiserror::Error)]
#[error("multiple joints match the requested assignment")]
pub(super) struct AmbiguousJoint;

fn unique_joint<'a>(
    ids: impl Iterator<Item = &'a String>,
) -> Result<Option<String>, AmbiguousJoint> {
    let mut ids = ids;
    let Some(first) = ids.next() else {
        return Ok(None);
    };
    if ids.any(|id| id != first) {
        return Err(AmbiguousJoint);
    }
    Ok(Some(first.clone()))
}

pub(super) fn direct_joint(
    part: usize,
    pairs: &[JointParts],
) -> Result<Option<String>, AmbiguousJoint> {
    unique_joint(
        pairs
            .iter()
            .filter(|(_, a, b, _)| *a == part || *b == part)
            .map(|(id, ..)| id),
    )
}

/// A rotation sensor may share the shaft of an existing motor joint.
pub(super) fn find_shared_shaft_revolute(
    scene: &Scene<'_>,
    sensor_part: usize,
    joint_part_pairs: &[JointParts],
) -> Result<Option<String>, AmbiguousJoint> {
    let mut shafts = BTreeSet::new();
    for f in &scene.features {
        if f.kind() != "REVOLUTE" {
            continue;
        }
        let ents = &f.data.feature_data.mated_entities;
        if ents.len() < 2 {
            continue;
        }
        let Some((p0, p1)) = resolve_pair(scene, f, &ents[0], &ents[1]) else {
            continue;
        };
        let other = if p0 == sensor_part {
            p1
        } else if p1 == sensor_part {
            p0
        } else {
            continue;
        };
        let other_body = scene.parts[other].body;
        if other_body != 0 {
            shafts.insert(other_body);
        }
    }
    unique_joint(
        joint_part_pairs
            .iter()
            .filter(|(_, _, _, body)| shafts.contains(body))
            .map(|(id, ..)| id),
    )
}

#[cfg(test)]
mod assignment_tests {
    use super::*;

    #[test]
    fn only_one_distinct_direct_joint_is_automatic() {
        let pairs = [("shaft_a".into(), 0, 1, 1), ("shaft_b".into(), 2, 0, 2)];
        assert_eq!(direct_joint(0, &pairs), Err(AmbiguousJoint));
        assert_eq!(direct_joint(1, &pairs), Ok(Some("shaft_a".into())));
        assert_eq!(direct_joint(2, &pairs), Ok(Some("shaft_b".into())));
        assert_eq!(direct_joint(3, &pairs), Ok(None));
    }
}
