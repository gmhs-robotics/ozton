//! Find the LCD in the V5 component's local frame (+X right, +Y up, +Z out).
use std::collections::BTreeMap;

use ozton_robot_model::BrainScreenSpec;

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
