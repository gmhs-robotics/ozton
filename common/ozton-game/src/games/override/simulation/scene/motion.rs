use super::*;
pub(super) fn transforms(parts: &[Moving], score: Option<&ScoreRecord>) -> Vec<Mat4> {
    let details = score
        .and_then(|s| {
            <super::super::wire::Details as serde::Deserialize>::deserialize(&s.state).ok()
        })
        .unwrap_or_default();
    parts
        .iter()
        .map(|m| {
            let mount = m.part.transform;
            if m.part.root == "loader_body" {
                let pos = mount.transform_point3(Vec3::ZERO);
                let height = details
                    .loaders
                    .as_ref()
                    .map_or(0., |s| s.height(pos.x > 0., pos.z < 0.));
                return Mat4::from_translation(Vec3::Y * height as f32) * mount;
            }
            let state = details
                .toggle_states
                .get(&m.key)
                .copied()
                .unwrap_or_default();
            let angle = details
                .toggle_angles_rad
                .get(&m.key)
                .copied()
                .unwrap_or_else(|| state.angle());
            let [x, y, z] = details
                .toggle_offsets_m
                .get(&m.key)
                .copied()
                .unwrap_or_default()
                .map(|v| v as f32);
            Mat4::from_translation(vec3(x, z, -y)) * mount * Mat4::from_rotation_x(angle as f32)
        })
        .collect()
}
pub(super) fn sectors(root: &str) -> Option<Sectors> {
    use super::super::ToggleState::*;
    let neutral = Vec3::new(0., 0.866_025_4, 0.5);
    (root == "toggle_bar").then(|| Sectors {
        material: "toggle",
        faces: [(Neutral, "yellow"), (Red, "red"), (Blue, "blue")]
            .into_iter()
            .map(|(state, id)| {
                (
                    Mat4::from_rotation_x(-(state.angle() as f32)).transform_vector3(neutral),
                    id,
                )
            })
            .collect(),
    })
}

/// Use the same positive rotation about local X as the physics hinge.
pub(super) fn toggle_mounts() -> Vec<(String, Mat4)> {
    OverrideCompetitionField
        .build_spec(MatchMode::HeadToHead)
        .toggles
        .into_iter()
        .map(|t| {
            let [x, y, h] = t.center_m.map(|v| v as f32);
            let [dx, dy, _] = t.hinge_axis.map(|v| v as f32);
            (
                t.quadrant,
                Mat4::from_translation(vec3(x, h, -y)) * Mat4::from_rotation_y(dy.atan2(dx)),
            )
        })
        .collect()
}
