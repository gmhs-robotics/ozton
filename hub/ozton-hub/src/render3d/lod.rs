//! Project the simplifier's object-space error into each viewport independently.
use super::{Mat4, ScenePass};
use crate::models::gpu::Detail;

fn pixels_per_unit(detail: &Detail, clip: Mat4, size: emath::Vec2) -> Option<f32> {
    let c = detail.center.extend(1.);
    let radius = |plane: glam::Vec4| plane.truncate().abs().dot(detail.half);
    let w = clip.row(3);
    // Reject only when the entire transformed box lies outside one clip plane.
    let mut scale = 0f32;
    for (i, span) in [size.x, size.y, 0.].into_iter().enumerate() {
        let axis = clip.row(i);
        for plane in [w + axis, w - axis] {
            if plane.dot(c) < -radius(plane) {
                return None;
            }
            scale = scale.max(plane.truncate().length_squared() * span * span);
        }
    }
    // At the nearest point in the box, bound the perspective divide using
    // |NDC| <= 1. This also handles orthographic and off-centre phone optics.
    let near = w.dot(c) - radius(w);
    Some(if near > 0. {
        0.5 * scale.sqrt() / near
    } else {
        f32::INFINITY
    })
}

pub(crate) fn select(pass: &mut ScenePass, size: emath::Vec2) -> (usize, usize) {
    const MAX_ERROR_PX: f32 = 0.65;
    let mut batches = std::collections::HashSet::new();
    let mut triangles = 0;
    pass.static_draws.retain_mut(|(mesh, world, _)| {
        let Some(detail) = mesh.detail.as_ref() else {
            return true;
        };
        let Some(scale) = pixels_per_unit(detail, pass.view_proj * *world, size) else {
            return false;
        };
        if !pass.effects.full_cad {
            if let Some((_, level)) = detail
                .levels
                .iter()
                .rev()
                .find(|(err, _)| scale * err <= MAX_ERROR_PX)
            {
                *mesh = level.clone();
            }
        }
        triangles += mesh.indices.len() / 3;
        batches.insert(mesh.id);
        true
    });
    (triangles, batches.len())
}
