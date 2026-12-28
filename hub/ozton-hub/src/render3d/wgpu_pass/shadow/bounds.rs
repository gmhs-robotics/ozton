use super::{Mat4, Vec3, GL_TO_WGPU};

pub(in crate::render3d::wgpu_pass) struct ShadowFit {
    pub light_view_proj: Mat4,
    pub params: [f32; 4],
}

impl ShadowFit {
    pub(super) const DISABLED: Self = Self {
        light_view_proj: Mat4::IDENTITY,
        params: [0.0, 0.0, 0.0, 0.0],
    };
}

pub(super) fn expand_box(min: &mut Vec3, max: &mut Vec3, point: Vec3) {
    if point.is_finite() {
        *min = min.min(point);
        *max = max.max(point);
    }
}

pub(super) fn world_aabb(local_min: Vec3, local_max: Vec3, world: Mat4) -> Option<(Vec3, Vec3)> {
    if !local_min.is_finite() || !local_max.is_finite() || local_min.x > local_max.x {
        return None;
    }
    let center = world.transform_point3((local_min + local_max) * 0.5);
    let half_local = (local_max - local_min) * 0.5;
    let half = Vec3::new(
        world.x_axis.x.abs() * half_local.x
            + world.y_axis.x.abs() * half_local.y
            + world.z_axis.x.abs() * half_local.z,
        world.x_axis.y.abs() * half_local.x
            + world.y_axis.y.abs() * half_local.y
            + world.z_axis.y.abs() * half_local.z,
        world.x_axis.z.abs() * half_local.x
            + world.y_axis.z.abs() * half_local.y
            + world.z_axis.z.abs() * half_local.z,
    );
    (center.is_finite() && half.is_finite()).then_some((center - half, center + half))
}

pub(super) fn fit_bounds(
    min: Vec3,
    max: Vec3,
    map_size: u32,
    light_dir: Vec3,
) -> Option<ShadowFit> {
    if min.x > max.x || !min.is_finite() || !max.is_finite() || map_size == 0 {
        return None;
    }
    let center = (min + max) * 0.5;
    let up = if light_dir.y.abs() > 0.99 {
        Vec3::Z
    } else {
        Vec3::Y
    };
    let base_view = Mat4::look_to_rh(center, -light_dir, up);
    let mut lmin = Vec3::splat(f32::INFINITY);
    let mut lmax = Vec3::splat(f32::NEG_INFINITY);
    for sx in [min.x, max.x] {
        for sy in [min.y, max.y] {
            for sz in [min.z, max.z] {
                let p = base_view.transform_point3(Vec3::new(sx, sy, sz));
                lmin = lmin.min(p);
                lmax = lmax.max(p);
            }
        }
    }
    // Snap the orthographic window center to shadow-map texels to prevent edge swimming.
    let span = (lmax.x - lmin.x).max(lmax.y - lmin.y).max(0.30) * 1.06;
    let texel_world_m = span / map_size as f32;
    let cx = (((lmin.x + lmax.x) * 0.5) / texel_world_m).floor() * texel_world_m;
    let cy = (((lmin.y + lmax.y) * 0.5) / texel_world_m).floor() * texel_world_m;
    let half = span * 0.5;

    let z_pad = (lmax.z - lmin.z).max(0.30) * 0.25 + 0.35;
    let z_near_view = lmax.z + z_pad;
    let z_far_view = lmin.z - z_pad;
    let depth = (z_near_view - z_far_view).max(0.25);
    let view = Mat4::from_translation(Vec3::new(0.0, 0.0, -z_near_view)) * base_view;
    let proj = Mat4::orthographic_rh_gl(cx - half, cx + half, cy - half, cy + half, 0.0, depth);
    let light_view_proj = GL_TO_WGPU * proj * view;

    // Gentle PCF kernel width (~1.25 texels) and NDC depth bias scaled for the fitted depth span.
    let pcf_step_uv = 1.25 / map_size as f32;
    let depth_bias = (0.0008 / depth).clamp(0.00015, 0.0012);
    Some(ShadowFit {
        light_view_proj,
        params: [1.0, texel_world_m, pcf_step_uv, depth_bias],
    })
}
