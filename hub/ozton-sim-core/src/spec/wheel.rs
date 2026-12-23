use super::*;
use crate::engineering::cad;

/// Helper to construct a wheel rigid body + explicit revolute joint for physics tests.
#[allow(clippy::too_many_arguments)]
pub fn add_wheel_assembly(
    bodies: &mut Vec<BodySpec>,
    joints: &mut Vec<JointSpec>,
    id: &str,
    name: &str,
    parent_body: &str,
    anchor_in_parent_m: [f64; 3],
    spin_axis_parent: [f64; 3],
    radius_m: f64,
    width_m: f64,
    mass_kg: f64,
    surface: ColliderSurface,
) -> String {
    let body_id = format!("{id}_body");
    let joint_id = format!("{id}_joint");
    let ax_len =
        (spin_axis_parent[0].powi(2) + spin_axis_parent[1].powi(2) + spin_axis_parent[2].powi(2))
            .sqrt()
            .max(1e-9);
    let ax = [
        spin_axis_parent[0] / ax_len,
        spin_axis_parent[1] / ax_len,
        spin_axis_parent[2] / ax_len,
    ];
    let cyl_quat = quat_from_z_to(ax);
    let i_ax = (0.5 * mass_kg * radius_m * radius_m).max(0.0005);
    let i_tr =
        (0.25 * mass_kg * radius_m * radius_m + mass_kg * width_m * width_m / 12.0).max(0.0004);
    let inertia_diag = [
        i_ax * ax[0].abs() + i_tr * (1.0 - ax[0].abs()),
        i_ax * ax[1].abs() + i_tr * (1.0 - ax[1].abs()),
        i_ax * ax[2].abs() + i_tr * (1.0 - ax[2].abs()),
    ];
    let material = matches!(surface, ColliderSurface::Standard)
        .then_some(crate::ContactMaterial::TRACTION_RUBBER);
    bodies.push(BodySpec {
        id: body_id.clone(),
        name: name.into(),
        is_chassis: false,
        mass_kg,
        com_local_m: [0.0; 3],
        inertia_diag_kg_m2: inertia_diag,
        initial_pos_local_m: anchor_in_parent_m,
        initial_quat_xyzw: identity_quat(),
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0; 3],
            local_quat_xyzw: cyl_quat,
            shape: ColliderShape::Cylinder {
                half_height_m: (width_m * 0.5).max(0.004),
                radius_m: radius_m.max(0.008),
            },
            material,
            restitution: cad::WHEEL_RESTITUTION,
            is_sensor: false,
            surface,
            occurrence: Vec::new(),
            optically_clear: false,
        }],
        mesh_node: Some(body_id.clone()),
    });
    joints.push(JointSpec {
        id: joint_id.clone(),
        name: format!("{name} axle"),
        onshape_feature_id: None,
        parent_body: parent_body.into(),
        child_body: body_id,
        kind: JointKind::Revolute {
            axis: ax,
            limits_rad: None,
        },
        parent_anchor_m: anchor_in_parent_m,
        child_anchor_m: [0.0; 3],
        damping: cad::DAMPING,
        stiffness: 0.0,
        home_position: 0.0,
    });
    joint_id
}
