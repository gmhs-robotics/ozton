struct Panel { direction: vec4f, color: vec4f, };
struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    viewport: vec4<f32>,
    light_view_proj: mat4x4<f32>,
    shadow_params: vec4<f32>,
    inverse_vp: mat4x4f,
    world: vec4f,
    light: vec4f,
    ambient: vec4f,
    panels: array<Panel, 4>,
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

@group(0) @binding(5) var wear: texture_2d<f32>;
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
    let ref_depth = ndc.z - frame.shadow_params.w;
    var sum = 0.0;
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

// Project in the original mesh's metre coordinates. Keep the longest axis
// along U on the sides of extrusions and use the cross section on end caps.
fn project(p: vec3<f32>, axis: u32, face: vec3<f32>) -> vec2<f32> {
    if face.x > max(face.y,face.z) { return select(p.yz,p.zy,axis==2u); }
    if face.y > face.z { return select(p.xz,p.zx,axis==2u); }
    return select(p.xy,p.yx,axis==1u);
}

// Hemispheric environment reflection. Direct panel highlights are evaluated separately.
fn studio(r: vec3<f32>, rough: f32) -> vec3<f32> {
    if frame.world.x == 2.0 || frame.world.x == 3.0 || frame.world.x == 5.0 {
        return environment(r,rough);
    }
    let blur = rough*rough;
    let up = smoothstep(-0.25-blur,0.35+blur,r.y);
    return frame.ambient.rgb * mix(0.6,2.8,up);
}

struct Surface {
    @location(0) color: vec4f,
    @location(1) material: vec4f,
};

@fragment fn fs_main(in: VsOut) -> @location(0) vec4f { return shade(in).color; }
@fragment fn fs_opaque(in: VsOut) -> Surface { return shade(in); }

const FOAM = 6u; // ozton_scene::texture::Surface::Foam
struct Finish { albedo: vec3f, rough: f32, normal: vec3f, };

fn view_direction(world_pos: vec3f) -> vec3f {
    let depth_axis = frame.inverse_vp[2];
    // Orthographic rays are parallel. Increasing clip depth points away from
    // the viewer, and it leaves the homogeneous coordinate unchanged.
    if depth_axis.w == 0.0 {
        return normalize(-depth_axis.xyz);
    }
    return normalize(frame.camera_pos.xyz - world_pos);
}

fn detail(in: VsOut, v: vec3f, flags: u32) -> Finish {
    var albedo = in.color.rgb;
    var rough = in.material.y;
    var n = normalize(in.world_normal);
    if dot(n, v) < 0.0 {
        n = -n;
    }
    if (flags & 1u) != 0u {
        let layer = u32(round(in.material.z));
        let face = abs(cross(dpdx(in.local), dpdy(in.local)));
        let uv = project(in.local, (layer >> 3u) & 3u, face) * in.material.w;
        let du = dpdx(uv);
        let dv = dpdy(uv);
        let dx = dpdx(in.world_pos);
        let dy = dpdy(in.world_pos);
        if (layer & 7u) != 0u {
            var tile = textureSampleGrad(tiles, tile_sampler, uv, i32(layer & 7u), du, dv) - vec4(0.5);
            if (layer & 7u) == FOAM {
                // Field-space wheel marks cross seams without repeating on each tile.
                let k = frame.light.w;
                let track = textureSampleGrad(wear, tile_sampler, in.world_pos.xz * k + 0.5,
                    dx.xz * k, dy.xz * k).r - 0.5;
                tile.a += 0.90 * track;
            }
            let t = cross(dy, n) * du.x + cross(n, dx) * dv.x;
            let b = cross(dy, n) * du.y + cross(n, dx) * dv.y;
            let scale = inverseSqrt(max(max(dot(t, t), dot(b, b)), 1e-18));
            n = normalize(n + scale * (t * tile.r + b * tile.g));
            rough = clamp(rough + tile.b, 0.08, 1.0);
            albedo *= 1.0 + tile.a;
        }
    }
    return Finish(albedo, rough, n);
}

fn shade(in: VsOut) -> Surface {
    let flags = u32(frame.camera_pos.w);
    if dot(in.world_normal, in.world_normal) < 0.01 {
        return Surface(in.color,vec4f(0));
    }
    let v = view_direction(in.world_pos);
    let finish = detail(in, v, flags);
    let albedo = finish.albedo;
    let rough = finish.rough;
    let n = finish.normal;
    let key_dir = frame.light.xyz;
    let shadow = sample_shadow(in.world_pos, n, key_dir);
    let base = pow(max(albedo, vec3(0.0)), vec3(2.2));
    if (u32(round(in.material.z)) & 7u) == FOAM {
        // Lambertian only. Retain the normal for AO with zero SSR weight.
        let color = display_studio(diffuse_lighting(n, base, shadow));
        return Surface(vec4f(color,in.color.a), vec4f(n*0.5+0.5,0.0));
    }
    let lighting = studio_lighting(n, v, base, in.material.x, rough,
        mix(vec3(0.04), base, in.material.x), shadow, (flags & 2u) != 0u);
    let color = vec4(display_studio(lighting.body + lighting.gloss), in.color.a);
    let strength = mix(0.18,0.72,in.material.x) * (1.0-smoothstep(0.12,0.62,rough));
    return Surface(color, vec4f(n*0.5+0.5,strength));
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
    let v = view_direction(in.world_pos);
    let finish = detail(in, v, flags);
    let albedo = finish.albedo;
    let rough = finish.rough;
    let n = finish.normal;
    let ndotv = clamp(dot(n, v), 0.0, 1.0);
    let key_dir = frame.light.xyz;
    let shadow = sample_shadow(in.world_pos, n, key_dir);

    // Polycarbonate IOR 1.585 -> F0 = ((1.585 - 1) / (1.585 + 1))^2 ~= 0.0512.
    let linear = pow(max(albedo, vec3(0.0)), vec3(2.2));
    let metal = in.material.x;
    let f0 = mix(vec3(0.0512), linear, metal);
    let fresnel = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - ndotv, 5.0);

    // Grazing-angle edge thickness gives thin cut polycarbonate edges a natural crisp sheen
    // while keeping straight-on views cleanly transparent.
    let edge = pow(1.0 - ndotv, 2.2);
    let body_alpha = clamp(in.color.a * (0.62 + 0.78 * edge), 0.03, 0.92);

    let lighting = studio_lighting(n, v, linear, metal, rough, f0, shadow, (flags & 2u) != 0u);
    let body_srgb = display_studio(lighting.body);
    let spec_srgb = display_studio(lighting.gloss);
    let refl = max(fresnel.r, max(fresnel.g, fresnel.b));
    let out_alpha = clamp(body_alpha + refl * 0.55, 0.0, 1.0);
    let premul = clamp(body_srgb * body_alpha + spec_srgb, vec3(0.0), vec3(1.0));
    return vec4(premul, out_alpha);
}
