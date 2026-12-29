//! Validate the direction of an explicit relation's speed ratio from the mating
//! pitch circles. A compound shaft may have different gears at different depths.
use ozton_robot_model::components::mechanical::gears::SpurGear;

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
