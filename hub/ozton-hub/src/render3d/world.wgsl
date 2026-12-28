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

@fragment fn fs_world(@builtin(position) p: vec4f) -> @location(0) vec4f {
    let uv = p.xy / frame.viewport.xy;
    let ndc = uv * vec2f(2,-2) + vec2f(-1,1);
    let ev = frame.world.y;
    if frame.world.x == 1.0 || (frame.world.x == 4.0 && !has_panorama()) {
        let q = uv - vec2f(0.48,0.36);
        let light = vec3f(0.013,0.018,0.036) + vec3f(0.084,0.115,0.15)*exp(-6.0*dot(q,q));
        return vec4f(display_studio(ev*light),1);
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
    return vec4f(display_studio(environment(ray,0.0)*ev),1);
}
