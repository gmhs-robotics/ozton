//! Structured `OZTON_<TYPE>_<USER_ID>` naming convention for user-defined CAD mate connectors.
//!
//! Example: naming two mate connectors on separate rigid bodies `OZTON_BAND_POD0` automatically
//! pairs them into a rubber band named `POD0` on import without clobbering existing user edits.

use std::collections::{BTreeMap, HashSet};

use super::{CadConnector, RobotCadBundle};
use crate::components::mechanical::rubber_band::{RubberBand, RubberBandModel, RubberBandSpec};

/// Semantic role parsed from `OZTON_<TYPE>_<USER_ID>`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum OztonConnectorKind {
    /// Rubber band anchor (`OZTON_BAND_<ID>`, `OZTON_RB_<ID>`, `OZTON_RUBBERBAND_<ID>`).
    Band,
    /// Robot-mounted AprilTag reference (`OZTON_TAG_<ID>`, `OZTON_APRILTAG_<ID>`).
    Tag,
    /// General or custom user-defined Ozton connector (`OZTON_<TYPE>_<ID>`).
    Custom(String),
}

impl OztonConnectorKind {
    pub fn short_label(&self) -> &str {
        match self {
            Self::Band => "BAND",
            Self::Tag => "TAG",
            Self::Custom(other) => other.as_str(),
        }
    }
}

/// Parsed `OZTON_<TYPE>_<USER_ID>` tag from a mate connector's Onshape feature name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OztonConnectorTag {
    pub kind: OztonConnectorKind,
    /// User-chosen identifier preserving original casing (e.g. `POD0`).
    pub user_id: String,
    /// Normalized uppercase key for matching paired connectors (`POD0`).
    pub normalized_id: String,
}

impl OztonConnectorTag {
    /// Parse `OZTON_<TYPE>_<USER_ID>` (case-insensitive prefix/type).
    ///
    /// Returns `None` for non-Ozton connectors or malformed names missing a type or user ID.
    pub fn parse(raw_name: &str) -> Option<Self> {
        let trimmed = raw_name.trim();
        let rest = strip_ozton_prefix(trimmed)?;
        let (raw_type, raw_id) = rest.split_once('_')?;
        let type_norm = raw_type.trim().to_ascii_uppercase();
        let user_id = raw_id.trim();
        if type_norm.is_empty() || user_id.is_empty() {
            return None;
        }
        let kind = match type_norm.as_str() {
            "BAND" | "RB" | "RUBBERBAND" => OztonConnectorKind::Band,
            "TAG" | "APRILTAG" => OztonConnectorKind::Tag,
            _ => OztonConnectorKind::Custom(type_norm),
        };
        Some(Self {
            kind,
            user_id: user_id.to_owned(),
            normalized_id: user_id.to_ascii_uppercase(),
        })
    }

    /// For `OZTON_TAG_*` connectors, extract a valid VEX robot tag36h11 ID (`200..=255`)
    /// from the whole `user_id` (e.g. `200`) or trailing `_200` token (e.g. `TOP_200`).
    pub fn apriltag_id(&self) -> Option<u32> {
        if self.kind != OztonConnectorKind::Tag {
            return None;
        }
        let candidate = self
            .user_id
            .rsplit('_')
            .next()
            .unwrap_or(&self.user_id)
            .trim_start_matches('#');
        candidate
            .parse::<u32>()
            .ok()
            .filter(|id| (200..=255).contains(id))
    }
}

fn strip_ozton_prefix(name: &str) -> Option<&str> {
    let prefix = name.get(..6)?;
    if prefix.eq_ignore_ascii_case("ozton_") {
        Some(&name[6..])
    } else {
        None
    }
}

impl CadConnector {
    /// Parse `OZTON_<TYPE>_<USER_ID>` if this mate connector follows the Ozton naming scheme.
    pub fn ozton_tag(&self) -> Option<OztonConnectorTag> {
        OztonConnectorTag::parse(&self.name)
    }

    pub fn is_ozton_defined(&self) -> bool {
        self.ozton_tag().is_some()
    }

    /// Concise display label (`POD0` for `OZTON_BAND_POD0`, or verbatim name otherwise).
    pub fn display_name(&self) -> String {
        match self.ozton_tag() {
            Some(tag) => tag.user_id,
            None => self.name.clone(),
        }
    }
}

/// Summary returned by [`RobotCadBundle::auto_connect_ozton_bands`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AutoConnectReport {
    pub connected: Vec<String>,
    pub warnings: Vec<String>,
}

impl RobotCadBundle {
    /// Compute a CAD mate connector's rest position `[right, forward, up]` in drivetrain coordinates.
    pub fn connector_drivetrain_pos(&self, connector: &CadConnector) -> [f64; 3] {
        let origin = self.effective_drivetrain_origin();
        let is_chassis = self
            .constraints
            .chassis_id()
            .is_some_and(|cid| cid == connector.body_id);
        if is_chassis {
            return origin.point_to_drivetrain(connector.position_body_m);
        }
        if let Some(body) = self
            .constraints
            .bodies
            .iter()
            .find(|b| b.id == connector.body_id)
        {
            let body_pos = origin.point_to_drivetrain(body.initial_pos_onshape_m);
            let body_quat = origin.quat_to_drivetrain(body.initial_quat_onshape_xyzw);
            let [qx, qy, qz, qw] = body_quat;
            let [vx, vy, vz] = connector.position_body_m;
            // Rotate vector `v` by unit quaternion `q = (qx, qy, qz, qw)`.
            let tx = 2.0 * (qy * vz - qz * vy);
            let ty = 2.0 * (qz * vx - qx * vz);
            let tz = 2.0 * (qx * vy - qy * vx);
            let rx = vx + qw * tx + (qy * tz - qz * ty);
            let ry = vy + qw * ty + (qz * tx - qx * tz);
            let rz = vz + qw * tz + (qx * ty - qy * tx);
            [body_pos[0] + rx, body_pos[1] + ry, body_pos[2] + rz]
        } else {
            origin.point_to_drivetrain(connector.position_body_m)
        }
    }

    /// Automatically pair `OZTON_BAND_<USER_ID>` mate connectors that share the same `<USER_ID>`
    /// across two distinct rigid bodies.
    ///
    /// Existing bands referencing the same anchor pair are preserved untouched so user curve/model
    /// customizations survive Onshape reimports.
    pub fn auto_connect_ozton_bands(&mut self) -> AutoConnectReport {
        let mut report = AutoConnectReport::default();
        let mut groups: BTreeMap<String, (String, Vec<CadConnector>)> = BTreeMap::new();
        for conn in &self.constraints.connectors {
            let Some(tag) = conn.ozton_tag() else {
                continue;
            };
            if tag.kind != OztonConnectorKind::Band {
                continue;
            }
            groups
                .entry(tag.normalized_id)
                .or_insert_with(|| (tag.user_id, Vec::new()))
                .1
                .push(conn.clone());
        }

        // Collect already-connected unordered anchor pairs so we never duplicate or clobber.
        let mut existing_pairs: HashSet<(String, String)> = self
            .overrides
            .components
            .rubber_bands
            .values()
            .map(|band| canonical_pair(&band.anchors[0], &band.anchors[1]))
            .collect();

        for (_norm_id, (user_id, members)) in groups {
            match members.as_slice() {
                [_only_one] => {
                    report.warnings.push(format!("OZTON_BAND_{user_id} has only one anchor. Add a second connector on the moving body."));
                }
                [a, b] => {
                    if a.body_id == b.body_id {
                        report.warnings.push(format!(
                            "OZTON_BAND_{user_id} connectors share the same rigid body; cannot auto-connect."
                        ));
                        continue;
                    }
                    let pair = canonical_pair(&a.id, &b.id);
                    if existing_pairs.contains(&pair) {
                        continue;
                    }
                    let pos_a = self.connector_drivetrain_pos(a);
                    let pos_b = self.connector_drivetrain_pos(b);
                    let dist_m = ((pos_a[0] - pos_b[0]).powi(2)
                        + (pos_a[1] - pos_b[1]).powi(2)
                        + (pos_a[2] - pos_b[2]).powi(2))
                    .sqrt()
                    .max(0.005);
                    let spec = RubberBandSpec::default_for_spacing(
                        RubberBandModel::OfficeDepot64Crepe,
                        dist_m,
                    );
                    let band = RubberBand::from_spec([a.id.clone(), b.id.clone()], spec);
                    let key = unique_band_key(&self.overrides.components.rubber_bands, &user_id);
                    self.overrides
                        .components
                        .rubber_bands
                        .insert(key.clone(), band);
                    existing_pairs.insert(pair);
                    report.connected.push(key);
                }
                many => {
                    report.warnings.push(format!(
                        "OZTON_BAND_{user_id} appears on {} connectors (expected 2 on separate rigid bodies); connect manually in Hub.",
                        many.len()
                    ));
                }
            }
        }
        report
    }

    /// True if the bundle contains at least one connector following the `OZTON_<TYPE>_<ID>` scheme.
    pub fn has_ozton_connectors(&self) -> bool {
        self.constraints
            .connectors
            .iter()
            .any(CadConnector::is_ozton_defined)
    }

    /// Count how many `OZTON_BAND_<ID>` pairs can still be auto-connected.
    pub fn pending_ozton_band_pairs(&self) -> usize {
        let mut groups: BTreeMap<String, Vec<&CadConnector>> = BTreeMap::new();
        for conn in &self.constraints.connectors {
            if let Some(tag) = conn.ozton_tag()
                && tag.kind == OztonConnectorKind::Band
            {
                groups.entry(tag.normalized_id).or_default().push(conn);
            }
        }
        let existing: HashSet<(String, String)> = self
            .overrides
            .components
            .rubber_bands
            .values()
            .map(|b| canonical_pair(&b.anchors[0], &b.anchors[1]))
            .collect();
        groups
            .values()
            .filter(|members| {
                matches!(members.as_slice(), [a, b] if a.body_id != b.body_id && !existing.contains(&canonical_pair(&a.id, &b.id)))
            })
            .count()
    }
}

fn canonical_pair(a: &str, b: &str) -> (String, String) {
    if a <= b {
        (a.to_owned(), b.to_owned())
    } else {
        (b.to_owned(), a.to_owned())
    }
}

fn unique_band_key(existing: &BTreeMap<String, RubberBand>, preferred: &str) -> String {
    if !existing.contains_key(preferred) {
        return preferred.to_owned();
    }
    (2..)
        .map(|n| format!("{preferred} ({n})"))
        .find(|candidate| !existing.contains_key(candidate))
        .expect("unused band key")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ozton_connector_naming_scheme() {
        let band = OztonConnectorTag::parse("OZTON_BAND_POD0").unwrap();
        assert_eq!(band.kind, OztonConnectorKind::Band);
        assert_eq!(band.user_id, "POD0");
        assert_eq!(band.normalized_id, "POD0");

        let case_insensitive = OztonConnectorTag::parse("ozton_band_lift_left_1").unwrap();
        assert_eq!(case_insensitive.kind, OztonConnectorKind::Band);
        assert_eq!(case_insensitive.user_id, "lift_left_1");
        assert_eq!(case_insensitive.normalized_id, "LIFT_LEFT_1");

        let tag = OztonConnectorTag::parse("OZTON_TAG_205").unwrap();
        assert_eq!(tag.kind, OztonConnectorKind::Tag);
        assert_eq!(tag.apriltag_id(), Some(205));

        let tag_named = OztonConnectorTag::parse("OZTON_TAG_TOP_220").unwrap();
        assert_eq!(tag_named.apriltag_id(), Some(220));

        let custom = OztonConnectorTag::parse("OZTON_HOOK_INTAKE_L").unwrap();
        assert_eq!(custom.kind, OztonConnectorKind::Custom("HOOK".into()));
        assert_eq!(custom.user_id, "INTAKE_L");

        assert!(OztonConnectorTag::parse("Mate connector 1").is_none());
        assert!(OztonConnectorTag::parse("OZTON_BAND_").is_none());
        assert!(OztonConnectorTag::parse("OZTON_ONLYTYPE").is_none());
    }

    #[test]
    fn auto_connects_matching_ozton_band_pairs_and_preserves_customizations() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a");
        let mut bundle = RobotCadBundle::load_from_project(&root).unwrap();
        let body_a = bundle.constraints.bodies[0].id.clone();
        let body_b = bundle.constraints.bodies[1].id.clone();
        bundle.constraints.connectors = vec![
            CadConnector {
                id: "feat_a".into(),
                name: "OZTON_BAND_POD0".into(),
                owner: "Frame".into(),
                body_id: body_a.clone(),
                position_body_m: [0.0, 0.0, 0.05],
            },
            CadConnector {
                id: "feat_b".into(),
                name: "OZTON_BAND_POD0".into(),
                owner: "Pod".into(),
                body_id: body_b.clone(),
                position_body_m: [0.0, 0.12, 0.05],
            },
            CadConnector {
                id: "feat_same_1".into(),
                name: "OZTON_BAND_BAD".into(),
                owner: "Frame".into(),
                body_id: body_a.clone(),
                position_body_m: [0.0, 0.0, 0.0],
            },
            CadConnector {
                id: "feat_same_2".into(),
                name: "OZTON_BAND_BAD".into(),
                owner: "Frame".into(),
                body_id: body_a,
                position_body_m: [0.0, 0.05, 0.0],
            },
        ];

        assert_eq!(bundle.pending_ozton_band_pairs(), 1);
        let first = bundle.auto_connect_ozton_bands();
        assert_eq!(first.connected, vec!["POD0".to_owned()]);
        assert_eq!(first.warnings.len(), 1);
        assert!(first.warnings[0].contains("OZTON_BAND_BAD"));
        assert_eq!(bundle.pending_ozton_band_pairs(), 0);

        let band = bundle
            .overrides
            .components
            .rubber_bands
            .get_mut("POD0")
            .unwrap();
        assert_eq!(band.anchors, ["feat_a".to_owned(), "feat_b".to_owned()]);
        assert!(band.validate_curve().is_ok());

        // Customizing the band must survive subsequent auto-connect passes / reimports.
        let custom_spec = RubberBandSpec::new(RubberBandModel::Vex32Epdm, 3, 2);
        band.apply_spec(custom_spec);
        let second = bundle.auto_connect_ozton_bands();
        assert!(second.connected.is_empty());
        assert_eq!(
            bundle.overrides.components.rubber_bands["POD0"].spec,
            Some(custom_spec)
        );
    }
}
