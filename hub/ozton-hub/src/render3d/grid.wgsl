struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    viewport: vec4<f32>,
    light_view_proj: mat4x4<f32>,
    shadow_params: vec4<f32>,
    inverse_vp: mat4x4f,
    world: vec4f,
    light: vec4f,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(0) @binding(3) var shadow_map: texture_depth_2d;
@group(0) @binding(4) var shadow_sampler: sampler_comparison;

fn sample_ground_shadow(world_pos: vec3<f32>) -> f32 {
    if frame.shadow_params.x < 0.5 {
        return 1.0;
    }
    let key_dir = frame.light.xyz;
    let normal_offset = frame.shadow_params.y * (0.6 + 1.4 * (1.0 - max(key_dir.y, 0.0)));
    let clip = frame.light_view_proj * vec4<f32>(world_pos + vec3<f32>(0.0, normal_offset, 0.0), 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-6);
    let uv = ndc.xy * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5);
    if uv.x <= 0.0 || uv.x >= 1.0 || uv.y <= 0.0 || uv.y >= 1.0 || ndc.z <= 0.0 || ndc.z >= 1.0 {
        return 1.0;
    }
    let step = frame.shadow_params.z;
    let ref_depth = ndc.z - frame.shadow_params.w;
    var sum = 0.0;
    for (var y = -1; y <= 1; y = y + 1) {
        for (var x = -1; x <= 1; x = x + 1) {
            let offset = vec2<f32>(f32(x), f32(y)) * step;
            sum += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + offset, ref_depth);
        }
    }
    return sum / 9.0;
}

struct GridVsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) world_xz: vec2<f32>,
    @location(1) @interpolate(flat) params: vec4<f32>,
};

@vertex
fn vs_grid(
    @builtin(vertex_index) vid: u32,
    @location(0) params: vec4<f32>,
) -> GridVsOut {
    let corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0,  1.0),
    );
    let half = params.x;
    let xz = corners[vid] * half;
    let world = vec4<f32>(xz.x, params.w, xz.y, 1.0);
    var out: GridVsOut;
    out.pos = frame.view_proj * world;
    out.world_xz = xz;
    out.params = params;
    return out;
}

fn grid_mask(coord: vec2<f32>, spacing: f32, half_width_px: f32) -> f32 {
    let p = coord / max(spacing, 1e-4);
    let d = max(fwidth(p), vec2<f32>(1e-5));
    let cell = abs(fract(p - 0.5) - 0.5) / d;
    let dist_px = min(cell.x, cell.y);
    return 1.0 - smoothstep(half_width_px - 0.45, half_width_px + 0.65, dist_px);
}

fn axis_mask(dist: f32, half_width_px: f32) -> f32 {
    let d = max(fwidth(dist), 1e-5);
    let dist_px = abs(dist) / d;
    return 1.0 - smoothstep(half_width_px - 0.45, half_width_px + 0.65, dist_px);
}

@fragment
fn fs_grid(in: GridVsOut) -> @location(0) vec4<f32> {
    let half = in.params.x;
    let minor_step = in.params.y;
    let major_step = in.params.z;
    let scale = max(frame.viewport.z, 1.0);
    let dark = frame.viewport.w > 0.5;

    let r = length(in.world_xz);
    let radial = 1.0 - smoothstep(half * 0.42, half * 0.98, r);
    if (radial <= 0.002) {
        discard;
    }

    let d_minor = fwidth(in.world_xz / max(minor_step, 1e-4));
    let minor_fade = 1.0 - smoothstep(0.28, 0.65, max(d_minor.x, d_minor.y));
    let minor = grid_mask(in.world_xz, minor_step, 0.42 * scale) * minor_fade;
    let major = grid_mask(in.world_xz, major_step, 0.62 * scale);
    let ax_x = axis_mask(in.world_xz.y, 0.85 * scale);
    let ax_z = axis_mask(in.world_xz.x, 0.85 * scale);

    let minor_col = select(vec4<f32>(0.29, 0.32, 0.38, 0.20), vec4<f32>(0.42, 0.45, 0.52, 0.24), dark);
    let major_col = select(vec4<f32>(0.18, 0.21, 0.27, 0.34), vec4<f32>(0.55, 0.58, 0.66, 0.38), dark);
    let x_col = select(vec4<f32>(0.78, 0.16, 0.20, 0.58), vec4<f32>(0.88, 0.35, 0.37, 0.58), dark);
    let z_col = select(vec4<f32>(0.12, 0.49, 0.24, 0.58), vec4<f32>(0.31, 0.72, 0.45, 0.58), dark);

    var rgb = minor_col.rgb;
    var a = minor * minor_col.a;
    let major_a = major * major_col.a;
    rgb = mix(rgb, major_col.rgb, select(0.0, 1.0, major_a >= a));
    a = max(a, major_a);

    let x_a = ax_x * x_col.a;
    let z_a = ax_z * z_col.a;
    if (x_a >= a && x_a >= z_a) {
        rgb = x_col.rgb;
        a = x_a;
    } else if (z_a >= a) {
        rgb = z_col.rgb;
        a = z_a;
    }

    let shadow = sample_ground_shadow(vec3<f32>(in.world_xz.x, in.params.w, in.world_xz.y));
    let shadow_a = (1.0 - shadow) * select(0.20, 0.34, dark);
    let out_a = (a + shadow_a * (1.0 - a)) * radial;
    if (out_a <= 0.002) {
        discard;
    }
    let denom = max(a + shadow_a * (1.0 - a), 1e-4);
    return vec4<f32>(rgb * (a / denom), out_a);
}
