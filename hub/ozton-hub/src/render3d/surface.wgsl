struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    viewport: vec4<f32>,
    light_view_proj: mat4x4<f32>,
    shadow_params: vec4<f32>,
    inverse_vp: mat4x4f,
    world: vec4f,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec4<f32>,
    @location(4) local: vec3<f32>,
};

@vertex
fn vs_static(
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec4<f32>,
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
    @location(8) n0: vec3<f32>,
    @location(9) n1: vec3<f32>,
    @location(10) n2: vec3<f32>,
    @location(11) tint: vec4<f32>,
) -> VsOut {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    let normal_mat = mat3x3<f32>(n0, n1, n2);
    let world_p = model * vec4<f32>(pos, 1.0);
    var out: VsOut;
    out.pos = frame.view_proj * world_p;
    out.world_pos = world_p.xyz;
    // Translucent instance tints mark overlays. Use the unlit shading path so
    // their contribution is set by the tint's opacity at every viewing angle.
    let is_overlay = tint.a > 0.0 && tint.a < 0.99;
    let n_len = length(normal);
    if (n_len > 0.05 && !is_overlay) {
        out.world_normal = normalize(normal_mat * normal);
    } else {
        out.world_normal = vec3<f32>(0.0, 0.0, 0.0);
    }
    out.color = select(color, tint, tint.a > 0.0);
    out.local = pos;
    out.material = material;
    return out;
}

@vertex
fn vs_dynamic(
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec4<f32>,
) -> VsOut {
    var out: VsOut;
    out.pos = frame.view_proj * vec4<f32>(pos, 1.0);
    out.world_pos = pos;
    let n_len = length(normal);
    if (n_len > 0.05) {
        out.world_normal = normalize(normal);
    } else {
        out.world_normal = vec3<f32>(0.0, 0.0, 0.0);
    }
    out.color = color;
    out.local = pos;
    out.material = material;
    return out;
}

@group(0) @binding(1) var tiles: texture_2d_array<f32>;
@group(0) @binding(2) var tile_sampler: sampler;
@group(0) @binding(3) var shadow_map: texture_depth_2d;
@group(0) @binding(4) var shadow_sampler: sampler_comparison;

// 3x3 hardware-PCF directional shadow lookup using textureSampleCompareLevel so it is
// valid inside non-uniform branches. Returns 1.0 (unoccluded) when disabled or outside.
fn sample_shadow(world_pos: vec3<f32>, n: vec3<f32>, key_dir: vec3<f32>) -> f32 {
    if frame.shadow_params.x < 0.5 {
        return 1.0;
    }
    let ndotl = max(dot(n, key_dir), 0.0);
    if ndotl <= 0.0 {
        return 1.0;
    }
    let normal_offset = frame.shadow_params.y * (0.6 + 1.4 * (1.0 - ndotl));
    let clip = frame.light_view_proj * vec4<f32>(world_pos + n * normal_offset, 1.0);
    let ndc = clip.xyz / max(clip.w, 1e-6);
    let uv = ndc.xy * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5);
    if uv.x <= 0.0 || uv.x >= 1.0 || uv.y <= 0.0 || uv.y >= 1.0 || ndc.z <= 0.0 || ndc.z >= 1.0 {
        return 1.0;
    }
    let step = frame.shadow_params.z;
    let ref_depth = ndc.z - frame.shadow_params.w;
    var sum = 0.0;
    if (u32(frame.camera_pos.w) & 4u) != 0u {
        // Group the six contributing texels per axis into three bilinear
        // pairs. This evaluates a [1,2,3,2,1] tent in nine hardware PCF taps.
        let size = vec2f(textureDimensions(shadow_map));
        let at = uv * size - 0.5;
        let base = floor(at) + 0.5;
        let t = fract(at);
        let weights = array<vec2f,3>(3.0-2.0*t, vec2f(5), 1.0+2.0*t);
        let offsets = array<vec2f,3>(-2.0+(2.0-t)/weights[0], (2.0+t)/5.0, 2.0+t/weights[2]);
        for (var y = 0; y < 3; y++) {
            for (var x = 0; x < 3; x++) {
                let coord = (base + vec2f(offsets[x].x,offsets[y].y)) / size;
                sum += weights[x].x * weights[y].y * textureSampleCompareLevel(shadow_map, shadow_sampler, coord, ref_depth);
            }
        }
        return sum / 81.0;
    }
    for (var y = -1; y <= 1; y = y + 1) {
        for (var x = -1; x <= 1; x = x + 1) {
            let offset = vec2<f32>(f32(x), f32(y)) * step;
            sum += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + offset, ref_depth);
        }
    }
    return sum / 9.0;
}

// Project in the original mesh's metre coordinates. Keep the longest axis
// along U on the sides of extrusions and use the cross section on end caps.
fn project(p: vec3<f32>, axis: u32, face: vec3<f32>) -> vec2<f32> {
    if face.x > max(face.y,face.z) { return select(p.yz,p.zy,axis==2u); }
    if face.y > face.z { return select(p.xz,p.zx,axis==2u); }
    return select(p.xy,p.yx,axis==1u);
}

// Analytic softboxes. Widen the lobes and conserve their integrated brightness
// as the finish gets rougher. No screen-space or secondary scene pass.
fn studio(r: vec3<f32>, rough: f32) -> vec3<f32> {
    if has_panorama() || frame.world.x == 2.0 || frame.world.x == 3.0 {
        return environment(r,rough);
    }
    let blur = rough*rough;
    let sky = mix(vec3(0.16,0.15,0.14),vec3(0.67,0.72,0.80),smoothstep(-0.25-blur,0.35+blur,r.y));
    let spread = 0.045+blur*blur;
    let key = exp((dot(r,normalize(vec3(-0.52,0.78,0.36)))-1.0)/spread);
    let strip = exp(-(r.x-0.68)*(r.x-0.68)/(0.006+spread*0.18))*max(r.y,0.0);
    return sky + vec3(0.19*key/spread + 0.12*strip/spread);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let flags = u32(frame.camera_pos.w);
    if dot(in.world_normal, in.world_normal) < 0.01 {
        return in.color;
    }
    var albedo = in.color.rgb;
    var rough = in.material.y;
    let v = normalize(frame.camera_pos.xyz - in.world_pos);
    var n = normalize(in.world_normal);
    if dot(n, v) < 0.0 {
        n = -n;
    }
    if (flags & 1u) != 0u {
        let layer = u32(round(in.material.z));
        let face = abs(cross(dpdx(in.local), dpdy(in.local)));
        let uv = project(in.local, layer >> 3u, face) * in.material.w;
        let du = dpdx(uv);
        let dv = dpdy(uv);
        let dx = dpdx(in.world_pos);
        let dy = dpdy(in.world_pos);
        if (layer & 7u) != 0u {
            let tile = textureSampleGrad(tiles, tile_sampler, uv, i32(layer & 7u), du, dv) - vec4(0.5);
            let t = cross(dy, n) * du.x + cross(n, dx) * dv.x;
            let b = cross(dy, n) * du.y + cross(n, dx) * dv.y;
            let scale = inverseSqrt(max(max(dot(t, t), dot(b, b)), 1e-18));
            n = normalize(n + scale * (t * tile.r + b * tile.g));
            rough = clamp(rough + tile.b, 0.08, 1.0);
            albedo *= 1.0 + tile.a;
        }
    }
    let key_dir = normalize(vec3(-0.52, 0.78, 0.36));
    let key = max(dot(n, key_dir), 0.0);
    let fill = max(dot(n, normalize(vec3(0.77, 0.34, -0.54))), 0.0);
    let shadow = sample_shadow(in.world_pos, n, key_dir);
    let light = 0.52 + 0.13 * n.y + 0.52 * key * shadow + 0.28 * fill;
    if (flags & 4u) != 0u {
        let base = pow(max(albedo, vec3(0.0)), vec3(2.2));
        let lighting = studio_lighting(n, v, base, in.material.x, rough,
            mix(vec3(0.04), base, in.material.x), shadow, (flags & 2u) != 0u);
        return vec4(display_studio(lighting.body + lighting.gloss), in.color.a);
    }
    if (flags & 2u) == 0u {
        return vec4(albedo * sqrt(light), in.color.a);
    }
    let linear = pow(max(albedo, vec3(0.0)), vec3(2.2));
    let metal = in.material.x;
    let f0 = mix(vec3(0.04), linear, metal);
    let fresnel = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - clamp(dot(n, v), 0.0, 1.0), 5.0);
    let specular = studio(reflect(-v, n), rough) * fresnel * mix(0.65, 1.0, shadow);
    let diffuse = linear * (1.0 - metal) * (vec3(1.0) - fresnel) * light;
    let lit = diffuse + specular;
    let display = lit / (vec3(1.0) + max(lit - vec3(0.8), vec3(0.0)));
    return vec4(pow(display, vec3(1.0 / 2.2)), in.color.a);
}

// Premultiplied-alpha dielectric shader for clear/tinted/frosted polycarbonate and acrylic.
// Unattenuated Fresnel specular highlights keep clear plastic glossy and legible against dark
// backgrounds while letting the floor grid, axes, and interior hardware show cleanly through.
@fragment
fn fs_translucent(in: VsOut) -> @location(0) vec4<f32> {
    let flags = u32(frame.camera_pos.w);
    if dot(in.world_normal, in.world_normal) < 0.01 {
        return vec4(in.color.rgb * in.color.a, in.color.a);
    }
    var albedo = in.color.rgb;
    var rough = in.material.y;
    let v = normalize(frame.camera_pos.xyz - in.world_pos);
    var n = normalize(in.world_normal);
    if dot(n, v) < 0.0 {
        n = -n;
    }
    if (flags & 1u) != 0u {
        let layer = u32(round(in.material.z));
        let face = abs(cross(dpdx(in.local), dpdy(in.local)));
        let uv = project(in.local, layer >> 3u, face) * in.material.w;
        let du = dpdx(uv);
        let dv = dpdy(uv);
        let dx = dpdx(in.world_pos);
        let dy = dpdy(in.world_pos);
        if (layer & 7u) != 0u {
            let tile = textureSampleGrad(tiles, tile_sampler, uv, i32(layer & 7u), du, dv) - vec4(0.5);
            let t = cross(dy, n) * du.x + cross(n, dx) * dv.x;
            let b = cross(dy, n) * du.y + cross(n, dx) * dv.y;
            let scale = inverseSqrt(max(max(dot(t, t), dot(b, b)), 1e-18));
            n = normalize(n + scale * (t * tile.r + b * tile.g));
            rough = clamp(rough + tile.b, 0.08, 1.0);
            albedo *= 1.0 + tile.a;
        }
    }
    let ndotv = clamp(dot(n, v), 0.0, 1.0);
    let key_dir = normalize(vec3(-0.52, 0.78, 0.36));
    let fill_dir = normalize(vec3(0.77, 0.34, -0.54));
    let key = max(dot(n, key_dir), 0.0);
    let fill = max(dot(n, fill_dir), 0.0);
    let shadow = sample_shadow(in.world_pos, n, key_dir);
    let light = 0.52 + 0.13 * n.y + 0.52 * key * shadow + 0.28 * fill;

    // Polycarbonate IOR 1.585 -> F0 = ((1.585 - 1) / (1.585 + 1))^2 ~= 0.0512.
    let linear = pow(max(albedo, vec3(0.0)), vec3(2.2));
    let metal = in.material.x;
    let f0 = mix(vec3(0.0512), linear, metal);
    let fresnel = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - ndotv, 5.0);

    // Grazing-angle edge thickness gives thin cut polycarbonate edges a natural crisp sheen
    // while keeping straight-on views cleanly transparent.
    let edge = pow(1.0 - ndotv, 2.2);
    let body_alpha = clamp(in.color.a * (0.62 + 0.78 * edge), 0.03, 0.92);

    var spec_srgb: vec3<f32>;
    var body_srgb: vec3<f32>;
    if (flags & 4u) != 0u {
        let lighting = studio_lighting(n, v, linear, metal, rough, f0, shadow, (flags & 2u) != 0u);
        body_srgb = display_studio(lighting.body);
        spec_srgb = display_studio(lighting.gloss);
    } else if (flags & 2u) != 0u {
        let specular = studio(reflect(-v, n), rough) * fresnel * mix(0.65, 1.0, shadow);
        let diffuse = linear * (1.0 - metal) * (vec3(1.0) - fresnel) * light;
        let tone_body = diffuse / (vec3(1.0) + max(diffuse - vec3(0.8), vec3(0.0)));
        let tone_spec = specular / (vec3(1.0) + max(specular - vec3(0.8), vec3(0.0)));
        body_srgb = pow(max(tone_body, vec3(0.0)), vec3(1.0 / 2.2));
        spec_srgb = pow(max(tone_spec, vec3(0.0)), vec3(1.0 / 2.2));
    } else {
        let h_key = normalize(key_dir + v);
        let h_fill = normalize(fill_dir + v);
        let shininess = mix(96.0, 10.0, rough * rough);
        let spec_lobe = 0.75 * pow(max(dot(n, h_key), 0.0), shininess) * shadow
            + 0.30 * pow(max(dot(n, h_fill), 0.0), shininess * 0.6);
        let rim_sky = mix(
            vec3(0.45, 0.56, 0.66),
            vec3(0.88, 0.95, 1.0),
            clamp(n.y * 0.5 + 0.5, 0.0, 1.0),
        );
        body_srgb = albedo * sqrt(light);
        spec_srgb = rim_sky * fresnel * 0.95 + vec3(spec_lobe * (0.16 + 0.55 * (1.0 - rough)));
    }
    let refl = max(fresnel.r, max(fresnel.g, fresnel.b));
    let out_alpha = clamp(body_alpha + refl * 0.55, 0.0, 1.0);
    let premul = clamp(body_srgb * body_alpha + spec_srgb, vec3(0.0), vec3(1.0));
    return vec4(premul, out_alpha);
}
