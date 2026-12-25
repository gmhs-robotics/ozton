//! Validate the direction of an explicit relation's speed ratio from the mating
//! pitch circles. A compound shaft may have different gears at different depths.
use ozton_sim_core::components::mechanical::gears::SpurGear;

use super::*;

pub(super) fn resolve_ratios(
    relations: &mut [CadGearRelation],
    joints: &[CadRevoluteJoint],
    gears: &[CadGearMeta],
    warnings: &mut Vec<String>,
) {
    let shaft = |id: &str| joints.iter().find(|j| j.id == id);
    let size = |g: &CadGearMeta| SpurGear {
        series: g.series,
        teeth: g.teeth,
    };
    for relation in relations {
        let (Some(a), Some(b)) = (shaft(&relation.joint_a), shaft(&relation.joint_b)) else {
            continue;
        };
        if dot(a.axis_onshape, b.axis_onshape).abs() < 0.9999 {
            continue;
        }
        let mut candidates = Vec::new();
        for ga in gears.iter().filter(|g| g.body_id == a.child_body) {
            for gb in gears.iter().filter(|g| g.body_id == b.child_body) {
                let delta = sub(ga.center_onshape_m, gb.center_onshape_m);
                let (sa, sb) = (size(ga), size(gb));
                if dot(delta, a.axis_onshape).abs() >= (sa.face_width_m() + sb.face_width_m()) * 0.5
                {
                    continue;
                }
                let distance = norm(cross(delta, a.axis_onshape));
                let pitch = sa.pitch_radius_m() + sb.pitch_radius_m();
                // Reject non-contacting shafts (belts, chains, or remote relations).
                if (distance - pitch).abs()
                    <= (sa.outside_diameter_m() + sb.outside_diameter_m()) * 0.5 - pitch
                {
                    candidates.push((sa.teeth, sb.teeth));
                }
            }
        }
        candidates.sort_unstable();
        candidates.dedup();
        if let &[(driver, driven)] = candidates.as_slice() {
            let measured = f64::from(driver) / f64::from(driven);
            let ratio = relation.ratio_b_per_a;
            if (ratio - measured).abs() > 1e-6 && (ratio * measured - 1.).abs() < 1e-6 {
                relation.ratio_b_per_a = measured;
                warnings.push(format!("{}: resolved reciprocal ratio from meshing {driver}T and {driven}T gears ({ratio} to {measured})",relation.name));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::GearSeries;

    use super::*;

    #[test]
    fn only_correct_reciprocal_when_gears_mesh() {
        let joints = ["a", "b"].map(|id| CadRevoluteJoint {
            id: id.into(),
            name: id.into(),
            onshape_feature_id: id.into(),
            parent_body: "base".into(),
            child_body: id.into(),
            axis_in_parent: Z,
            axis_onshape: Z,
            anchor_onshape_m: [0.; 3],
            parent_anchor_m: [0.; 3],
            child_anchor_m: [0.; 3],
            limits_rad: None,
            damping: 0.,
        });
        let series = GearSeries::HighStrengthV2;
        let mut gears = [("a", 12), ("b", 36)].map(|(id, teeth)| CadGearMeta {
            body_id: id.into(),
            name: id.into(),
            occurrence: vec![],
            series,
            teeth,
            center_onshape_m: [0.; 3],
        });
        let mut relations = [CadGearRelation {
            id: "r".into(),
            name: "test".into(),
            onshape_feature_id: "r".into(),
            joint_a: "a".into(),
            joint_b: "b".into(),
            ratio_b_per_a: 3.,
            reverse_direction: true,
            efficiency: 1.,
        }];
        let spacing = gears
            .iter()
            .map(|g| {
                SpurGear {
                    teeth: g.teeth,
                    series,
                }
                .pitch_radius_m()
            })
            .sum();
        let mut warnings = vec![];
        gears[1].center_onshape_m = [spacing, 0., 1.];
        resolve_ratios(&mut relations, &joints, &gears, &mut warnings);
        assert_eq!(relations[0].ratio_b_per_a, 3.);
        gears[1].center_onshape_m[2] = 0.;
        resolve_ratios(&mut relations, &joints, &gears, &mut warnings);
        assert_eq!(relations[0].ratio_b_per_a, 1. / 3.);
        assert!(relations[0].reverse_direction);
        assert_eq!(warnings.len(), 1);
    }
}
