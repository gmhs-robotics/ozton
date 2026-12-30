//! Manual placement from a picked point in the Robot viewport.
mod paper;
use glam::Vec3;
use ozton_analysis::project::RobotTag;

pub(crate) const DEFAULT_SIZE_M: f64 = 0.0635;
pub(crate) const SIZES_M: std::ops::RangeInclusive<f64> =
    f32::MIN_POSITIVE as f64..=f32::MAX as f64;

pub(crate) fn at_point(
    point: Vec3,
    size_m: f64,
    existing: &[RobotTag],
) -> Result<RobotTag, String> {
    let [first, last] = ozton_scene::field_map::field_map().apriltag.robot_id_range;
    let id = (u32::from(first)..=u32::from(last))
        .find(|id| existing.iter().all(|tag| tag.id != *id))
        .ok_or("All robot AprilTag IDs are in use.")?;
    let tag = RobotTag {
        id,
        size_m,
        right_m: point.x.into(),
        forward_m: -f64::from(point.z),
        height_m: point.y.into(),
        top_yaw_rad: 0.0,
        side_mount: false,
    };
    tag.validate().map_err(|e| e.to_string())?;
    Ok(tag)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_center_at_pick_and_reuses_free_ids() {
        let point = Vec3::new(-0.125, 0.375, -0.25);
        let tag = at_point(point, 0.0762, &[]).unwrap();
        assert_eq!(tag.id, 200);
        assert_eq!(
            [tag.right_m, tag.forward_m, tag.height_m],
            [-0.125, 0.25, 0.375]
        );
        assert_eq!(tag.size_m, 0.0762);
        let occupied = [tag, RobotTag { id: 202, ..tag }];
        assert_eq!(at_point(point, tag.size_m, &occupied).unwrap().id, 201);
    }

    #[test]
    fn rejects_invalid_measurements_and_exhausted_ids() {
        assert!(at_point(Vec3::ZERO, DEFAULT_SIZE_M, &[]).is_err());
        assert!(at_point(Vec3::Y, 0., &[]).is_err());
        let tag = at_point(Vec3::Y, DEFAULT_SIZE_M, &[]).unwrap();
        let full: Vec<_> = (200..=255).map(|id| RobotTag { id, ..tag }).collect();
        assert!(at_point(Vec3::Y, DEFAULT_SIZE_M, &full).is_err());
    }
}
