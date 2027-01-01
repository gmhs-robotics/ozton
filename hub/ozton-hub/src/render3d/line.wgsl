struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    viewport: vec4<f32>,
    light_view_proj: mat4x4f,
    shadow_params: vec4f,
    inverse_vp: mat4x4f,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;

struct LineVsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) @interpolate(flat) p_a: vec2<f32>,
    @location(1) @interpolate(flat) p_b: vec2<f32>,
    @location(2) @interpolate(flat) color_a: vec4<f32>,
    @location(3) @interpolate(flat) color_b: vec4<f32>,
    @location(4) @interpolate(flat) params: vec2<f32>,
};

override floor_y: f32;

@vertex
fn vs_line(
    @builtin(vertex_index) vid: u32,
    @location(0) a: vec3<f32>,
    @location(1) width_px: f32,
    @location(2) b: vec3<f32>,
    @location(3) feather_px: f32,
    @location(4) color_a: vec4<f32>,
    @location(5) color_b: vec4<f32>,
) -> LineVsOut {
    let quad = array<vec2<f32>, 6>(
        vec2<f32>(0.0, -1.0),
        vec2<f32>(1.0, -1.0),
        vec2<f32>(1.0,  1.0),
        vec2<f32>(0.0, -1.0),
        vec2<f32>(1.0,  1.0),
        vec2<f32>(0.0,  1.0),
    );
    var out: LineVsOut;
    let clip_a = frame.view_proj * vec4<f32>(a, 1.0);
    let clip_b = frame.view_proj * vec4<f32>(b, 1.0);
    let d_a = clip_a.z;
    let d_b = clip_b.z;
    if (d_a < 0.0 && d_b < 0.0) {
        out.pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
        return out;
    }
    var ca = clip_a;
    var cb = clip_b;
    var col_a = color_a;
    var col_b = color_b;
    if (d_a < 0.0) {
        let t = -d_a / max(d_b - d_a, 1e-6);
        ca = mix(clip_a, clip_b, t);
        col_a = mix(color_a, color_b, t);
    } else if (d_b < 0.0) {
        let t = d_a / max(d_a - d_b, 1e-6);
        cb = mix(clip_a, clip_b, t);
        col_b = mix(color_a, color_b, t);
    }
    if (ca.w <= 1e-5 || cb.w <= 1e-5) {
        out.pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
        return out;
    }

    let vp = max(frame.viewport.xy, vec2<f32>(1.0, 1.0));
    let scale = max(frame.viewport.z, 1.0);
    let p_a = ((ca.xy / ca.w) * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5)) * vp;
    let p_b = ((cb.xy / cb.w) * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5)) * vp;

    let phys_w = max(width_px * scale, 0.0);
    let eff_w = max(phys_w, 1.0);
    let alpha_scale = select(1.0, phys_w, phys_w < 1.0);
    let half_w = eff_w * 0.5;
    let aa = select(max(feather_px, 0.45), 0.55, feather_px <= 0.0);
    let pad = half_w + aa + 0.5;

    let delta = p_b - p_a;
    let seg_len = length(delta);
    let dir = select(vec2<f32>(1.0, 0.0), delta / max(seg_len, 1e-6), seg_len > 1e-4);
    let perp = vec2<f32>(-dir.y, dir.x);

    let q = quad[vid];
    let end_t = q.x;
    let base_p = mix(p_a, p_b, end_t);
    let cap_offset = dir * select(-pad, pad, end_t > 0.5);
    let side_offset = perp * (q.y * pad);
    let p_cur = base_p + cap_offset + side_offset;

    let base_clip = mix(ca, cb, end_t);
    let ndc_cur = (p_cur / vp - vec2<f32>(0.5, 0.5)) * vec2<f32>(2.0, -2.0);
    let xy = ndc_cur * base_clip.w;
    var depth = base_clip.z;
    // Screen-space expansion otherwise buries half the stroke in the tiles
    // at shallow viewing angles. Keep its caps and halo on the same plane.
    if (a.y == floor_y && b.y == floor_y) {
        let plane = vec4f(0.0, 1.0, 0.0, -floor_y) * frame.inverse_vp;
        if (abs(plane.z) > 1e-6) {
            depth -= dot(plane.xy, xy - base_clip.xy) / plane.z;
        }
    }
    out.pos = vec4<f32>(xy, depth, base_clip.w);
    out.p_a = p_a;
    out.p_b = p_b;
    out.color_a = vec4<f32>(col_a.rgb, col_a.a * alpha_scale);
    out.color_b = vec4<f32>(col_b.rgb, col_b.a * alpha_scale);
    out.params = vec2<f32>(half_w, aa);
    return out;
}

@fragment
fn fs_line(in: LineVsOut) -> @location(0) vec4<f32> {
    let ba = in.p_b - in.p_a;
    let pa = in.pos.xy - in.p_a;
    let denom = dot(ba, ba);
    let h = select(0.0, clamp(dot(pa, ba) / max(denom, 1e-6), 0.0, 1.0), denom > 1e-4);
    let dist = length(pa - ba * h);
    let half_w = in.params.x;
    let aa = in.params.y;
    let coverage = 1.0 - smoothstep(half_w - aa, half_w + aa, dist);
    if (coverage <= 0.002) {
        discard;
    }
    let col = mix(in.color_a, in.color_b, h);
    return vec4<f32>(col.rgb, col.a * coverage);
}
