//! Find the LCD in the V5 component's local frame (+X right, +Y up, +Z out).
use std::collections::BTreeMap;

use ozton_sim_core::BrainScreenSpec;

use crate::{
    geometry::{Bounds, TriangleMesh},
    math::*,
};

pub(super) fn from_mesh(
    mesh: &TriangleMesh,
    mount: Matrix,
    body_id: &str,
) -> Option<BrainScreenSpec> {
    // Combine coplanar front-facing triangles, allowing for GLB f32 rounding.
    let bounds = mesh.aabb()?;
    let mut planes = BTreeMap::<i64, (Bounds, f64)>::new();
    for tri in &mesh.triangles {
        let vertices = tri.map(|i| mesh.vertices[i as usize]);
        let [a, b, c] = vertices;
        let normal = cross(sub(b, a), sub(c, a));
        if normal[2] <= 0. || normal[2] < norm(normal) * 0.99999 {
            continue;
        }
        let plane = planes
            .entry((a[2] * 1e6).round() as i64)
            .or_insert((Bounds { min: a, max: a }, 0.));
        for p in vertices {
            for (i, v) in p.into_iter().enumerate() {
                plane.0.min[i] = plane.0.min[i].min(v);
                plane.0.max[i] = plane.0.max[i].max(v);
            }
        }
        plane.1 += normal[2] * 0.5;
    }
    // A screen is a filled rectangle on the front half of the enclosure.
    // Reject the case, bezel, PCB and buttons by occupancy and V5 pixel aspect.
    let (lcd, _) = planes
        .into_values()
        .filter(|(rect, area)| {
            let [w, h, _] = rect.size();
            rect.min[2] > bounds.center()[2]
                && w > bounds.size()[0] * 0.5
                && (w / h / (480. / 272.) - 1.).abs() < 0.05
                && (area / (w * h) - 1.).abs() < 0.05
        })
        .max_by(|a, b| a.0.min[2].total_cmp(&b.0.min[2]))?;
    let mut center = lcd.center();
    // Project the LCD to the outside of the protective cover.
    center[2] = bounds.max[2];
    Some(BrainScreenSpec {
        body_id: body_id.into(),
        center_m: point(mount, center),
        right_axis: unit(rot(mount, X)),
        down_axis: unit(rot(mount, scale(Y, -1.))),
        normal_axis: unit(rot(mount, Z)),
        width_m: lcd.size()[0],
        height_m: lcd.size()[1],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn transformed_lcd_requires_a_filled_front_face() {
        let mut mesh = TriangleMesh {
            name: String::new(),
            occurrence: vec![],
            transform: ID,
            vertices: vec![
                [0., 0., 0.],
                [0.14, 0.08, 0.04],
                [0.02, 0.01, 0.03],
                [0.116, 0.01, 0.03],
                [0.116, 0.0644, 0.03],
                [0.02, 0.0644, 0.03],
            ],
            triangles: vec![[2, 3, 4], [2, 4, 5]],
        };
        let screen = from_mesh(&mesh, frame(Y, Z, X, [1., 0., 0.]), "base").unwrap();
        assert!(norm(sub(screen.center_m, [1.04, 0.068, 0.0372])) < 1e-9);
        assert_eq!(screen.down_axis, scale(Z, -1.));
        mesh.triangles.pop();
        assert!(from_mesh(&mesh, ID, "base").is_none());
    }
}
