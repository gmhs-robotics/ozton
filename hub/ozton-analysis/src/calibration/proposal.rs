use std::collections::BTreeSet;

use ozton_robot::calibration::Calibration;
use serde_json::Value;

use super::Report;

pub struct Proposal {
    pub profile: Calibration,
    pub changes: Vec<ValueChange>,
}

pub struct ValueChange {
    /// JSON pointer within the calibration profile.
    pub path: String,
    pub before: Option<Value>,
    pub after: Option<Value>,
}

impl Report {
    pub fn proposal(&self, current: Option<&Calibration>) -> serde_json::Result<Proposal> {
        let mut profile = current.cloned().unwrap_or_default();
        profile.merge(&self.profile);
        let mut changes = Vec::new();
        collect_changes(
            "",
            &serde_json::to_value(current)?,
            &serde_json::to_value(&profile)?,
            &mut changes,
        );
        Ok(Proposal { profile, changes })
    }
}

fn collect_changes(path: &str, before: &Value, after: &Value, changes: &mut Vec<ValueChange>) {
    if before == after {
        return;
    }
    if before.is_object() || after.is_object() {
        let keys: BTreeSet<_> = before
            .as_object()
            .into_iter()
            .chain(after.as_object())
            .flat_map(|object| object.keys())
            .collect();
        for key in keys {
            let child = key.replace('~', "~0").replace('/', "~1");
            collect_changes(
                &format!("{path}/{child}"),
                &before[key],
                &after[key],
                changes,
            );
        }
    } else {
        changes.push(ValueChange {
            path: path.into(),
            before: (!before.is_null()).then(|| before.clone()),
            after: (!after.is_null()).then(|| after.clone()),
        });
    }
}

#[cfg(test)]
mod tests {
    use ozton_robot::{calibration::LinkFit, DeviceKind};
    use serde_json::json;

    use super::*;

    #[test]
    fn proposal_includes_only_values_changed_by_the_merge() {
        let link = LinkFit {
            kind: DeviceKind::Distance,
            latency_ms: Some(5),
            jitter_ms: Some(2),
            loss_probability: None,
        };
        let mut current = Calibration::default();
        current.smart_ports.insert(1, link);
        current.smart_ports.insert(2, link);
        let mut report = Report::default();
        report.profile.smart_ports.insert(
            1,
            LinkFit {
                latency_ms: Some(6),
                jitter_ms: None,
                ..link
            },
        );
        report.profile.smart_ports.insert(
            2,
            LinkFit {
                kind: DeviceKind::Rotation,
                jitter_ms: None,
                ..link
            },
        );
        report
            .profile
            .joint_damping_nm_s_rad
            .insert("joint/1".into(), 0.0123456789);

        let proposal = report.proposal(Some(&current)).unwrap();
        let change = |path| {
            proposal
                .changes
                .iter()
                .find(|change| change.path == path)
                .unwrap()
        };
        assert_eq!(proposal.changes.len(), 4);
        let damping = change("/joint_damping_nm_s_rad/joint~11");
        assert_eq!(damping.before, None);
        assert_eq!(damping.after, Some(json!(0.0123456789)));
        let latency = change("/smart_ports/1/latency_ms");
        assert_eq!(latency.before, Some(json!(5)));
        assert_eq!(latency.after, Some(json!(6)));
        let jitter = change("/smart_ports/2/jitter_ms");
        assert_eq!(jitter.before, Some(json!(2)));
        assert_eq!(jitter.after, None);
        assert!(report
            .proposal(Some(&proposal.profile))
            .unwrap()
            .changes
            .is_empty());
    }
}
