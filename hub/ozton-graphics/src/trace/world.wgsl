struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    viewport: vec4<f32>,
    inverse_vp: mat4x4f,
    world: vec4f,
    background: vec4f,
    tracing: vec4u,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;

@group(0) @binding(1) var tiles: texture_2d_array<f32>;
@group(0) @binding(2) var tile_sampler: sampler;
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

// The studio rig is specified in linear light. Approximate the angular size
// of each softbox by broadening the GGX slope distribution in quadrature.
struct Lighting {
    body: vec3<f32>,
    gloss: vec3<f32>,
}

fn softbox(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, color: vec3<f32>,
           radius: f32, rough: f32, f0: vec3<f32>, diffuse: vec3<f32>) -> Lighting {
    let nl = max(dot(n, l), 0.0);
    let nv = max(dot(n, v), 0.0001);
    let h = (v + l) * inverseSqrt(max(dot(v + l, v + l), 0.0001));
    let nh = clamp(dot(n, h), 0.0, 1.0);
    let a2 = min(1.0, rough * rough * rough * rough + radius * radius);
    let d = 1.0 + nh * nh * (a2 - 1.0);
    // GGX distribution times pi, height-correlated Smith visibility, Schlick Fresnel.
    let distribution = a2 / (d * d);
    let gv = nl * sqrt(nv * nv * (1.0 - a2) + a2);
    let gl = nv * sqrt(nl * nl * (1.0 - a2) + a2);
    let visibility = 0.5 / (gv + gl);
    let f = f0 + (vec3(1.0) - f0) * pow(1.0 - clamp(dot(v, h), 0.0, 1.0), 5.0);
    let incident = nl * color;
    return Lighting(incident * diffuse * (vec3(1.0) - f), incident * f * distribution * visibility);
}

fn studio_lighting(n: vec3<f32>, v: vec3<f32>, linear: vec3<f32>, metal: f32,
                   rough: f32, f0: vec3<f32>, shadow: f32, reflections: bool) -> Lighting {
    let diffuse = linear * (1.0 - metal);
    let key = softbox(n, v, normalize(vec3(-0.52, 0.78, 0.36)),
                      shadow * vec3(0.80, 0.76, 0.70), 0.18, rough, f0, diffuse);
    let fill = softbox(n, v, normalize(vec3(0.77, 0.34, -0.54)),
                       vec3(0.28, 0.34, 0.42), 0.32, rough, f0, diffuse);
    let rim = softbox(n, v, normalize(vec3(-0.35, 0.44, -0.88)),
                      vec3(0.17, 0.20, 0.24), 0.12, rough, f0, diffuse);
    let bounce = world_light(n,mix(vec3(0.16, 0.14, 0.13), vec3(0.34, 0.38, 0.43), 0.5 + 0.5 * n.y));
    var ambient = bounce * linear;
    if reflections {
        let grazing = pow(1.0 - clamp(dot(n, v), 0.0, 1.0), 5.0);
        let f = f0 + (max(vec3(1.0 - rough), f0) - f0) * grazing;
        ambient = bounce * diffuse * (vec3(1.0) - f)
            + studio(reflect(-v, n), rough) * f * mix(0.48, 0.75, shadow);
    }
    return Lighting(frame.world.y * (ambient + key.body + fill.body + rim.body), frame.world.y * (key.gloss + fill.gloss + rim.gloss));
}

// Compress only the shoulder and scale RGB together to retain the CAD finish hue.
fn display_studio(light: vec3<f32>) -> vec3<f32> {
    let peak = max(light.r, max(light.g, light.b));
    let shoulder = max(peak - 0.7, 0.0);
    let mapped = min(peak, 0.7) + 0.3 * shoulder / (0.3 + shoulder);
    return pow(max(light, vec3(0.0)) * (mapped / max(peak, 1e-6)), vec3(1.0 / 2.2));
}
// Linear environment radiance shared by the backdrop and surface lighting.
@group(0) @binding(5) var panorama: texture_2d<f32>;
@group(0) @binding(6) var world_sampler: sampler;

fn has_panorama() -> bool {
    return frame.world.x == 4.0 && frame.world.z > 0.0;
}

fn environment(ray: vec3f, rough: f32) -> vec3f {
    if has_panorama() {
        let uv = vec2f(atan2(ray.z,ray.x) * 0.15915494 + 0.5,
                       acos(clamp(ray.y,-1.0,1.0)) * 0.31830989);
        let lod = rough * f32(textureNumLevels(panorama)-1u);
        return textureSampleLevel(panorama,world_sampler,uv,lod).rgb;
    }
    let dusk = frame.world.x == 3.0;
    let horizon = select(vec3f(0.77,0.86,1.0),vec3f(1.0,0.41,0.17),dusk);
    let zenith = select(vec3f(0.06,0.27,0.68),vec3f(0.055,0.038,0.17),dusk);
    let floor_color = select(vec3f(0.12,0.18,0.22),vec3f(0.043,0.027,0.062),dusk);
    let sky = mix(horizon,zenith,smoothstep(0.0,0.94,ray.y));
    let tint = mix(floor_color,sky,smoothstep(-0.65-rough*0.25,0.04,ray.y));
    let sun = normalize(vec3f(-0.52,0.78,0.36));
    let glow = exp((dot(ray,sun)-1.0)/(0.025+rough*rough));
    return tint + glow*horizon*1.5;
}

fn world_light(n: vec3f, studio_color: vec3f) -> vec3f {
    if frame.world.x < 2.0 || (frame.world.x == 4.0 && !has_panorama()) { return studio_color; }
    return mix(studio_color,environment(n,0.9),0.45);
}

@vertex fn vs_world(@builtin(vertex_index) i: u32) -> @builtin(position) vec4f {
    let corner = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
    return vec4f(corner*2.0-1.0,1,1);
}

fn backdrop(p: vec4f) -> vec3f {
    let uv = p.xy / frame.viewport.xy;
    let ndc = uv * vec2f(2,-2) + vec2f(-1,1);

    if frame.world.x == 1.0 || (frame.world.x == 4.0 && !has_panorama()) {
        let q = uv - vec2f(0.48,0.36);
        let light = vec3f(0.013,0.018,0.036) + vec3f(0.084,0.115,0.15)*exp(-6.0*dot(q,q));
        return light;
    }
    let far = frame.inverse_vp * vec4f(ndc,1,1);
    let near = frame.inverse_vp * vec4f(ndc,0,1);
    var ray = normalize(far.xyz*near.w-near.xyz*far.w);
    // Parallel CAD projection uses a perspective backdrop around its view axis.
    if abs(far.w-near.w)<1e-5 {
        let axis = normalize(frame.inverse_vp[2].xyz);
        let right = normalize(frame.inverse_vp[0].xyz);
        let up = normalize(frame.inverse_vp[1].xyz);
        ray=normalize(axis+0.7*(ndc.x*right*frame.viewport.x/frame.viewport.y+ndc.y*up));
    }
    return environment(ray,0.0);
}

@fragment fn fs_world(@builtin(position) p: vec4f) -> @location(0) vec4f {
    return vec4f(display_studio(backdrop(p)*frame.world.y),1);
}
