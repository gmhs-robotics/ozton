// Reconstruct positions in metres for both parallel and perspective cameras.
struct Frame {
    vp: mat4x4f,
    eye: vec4f,
    viewport: vec4f,
    light_vp: mat4x4f,
    shadow: vec4f,
    inverse_vp: mat4x4f,
    world: vec4f,
};
@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var color: texture_2d<f32>;
@group(0) @binding(2) var material: texture_2d<f32>;
@group(0) @binding(3) var depth: texture_depth_2d;

@vertex fn fullscreen(@builtin(vertex_index) i: u32) -> @builtin(position) vec4f {
    return vec4f(vec2f(f32((i << 1u) & 2u), f32(i & 2u))*2.0-1.0,1,1);
}

fn position(pixel: vec2f, z: f32) -> vec3f {
    let ndc = pixel / frame.viewport.xy * vec2f(2,-2) + vec2f(-1,1);
    let p = frame.inverse_vp * vec4f(ndc,z,1);
    return p.xyz / p.w;
}

// Deterministic spiral in the local hemisphere. Reject grazing samples on
// the same plane and occluders outside a 6 cm neighbourhood.
fn ambient(pixel: vec2f, p: vec3f, n: vec3f, metres: f32) -> f32 {
    let radius = clamp(0.06 / metres, 2.0, 42.0);
    var dir = vec2f(1,0);
    var sum = 0.0;
    for (var i=0; i<12; i++) {
        let t = (f32(i)+1.0)/12.0;
        let at = pixel + round(dir * (1.0 + radius*t*t));
        dir = mat2x2f(-0.737369,0.675490,-0.675490,-0.737369) * dir;
        if any(at < vec2f(0)) || any(at >= frame.viewport.xy) { continue; }
        let d = position(at,textureLoad(depth,vec2i(at),0)) - p;
        let dist = max(length(d),0.0001);
        sum += max(0.0,dot(n,d)/dist - 0.09) * (1.0-smoothstep(0.0,0.06,dist));
    }
    return 1.0 - min(0.32, sum * (0.95/12.0));
}

// Project the reflected ray into the scene depth buffer. Only accept
// front-to-back crossings, fading uncertain hits into the existing studio lobe.
fn reflection(p: vec3f, ray: vec3f, metres: f32) -> vec4f {
    let start = frame.vp * vec4f(p,1);
    let delta = frame.vp * vec4f(ray,0);
    var step = max(0.002,metres*1.5);
    var t = step;
    var front = false;
    for (var i=0; i<24; i++) {
        let clip = start + delta*t;
        let uv = clip.xy / clip.w * vec2f(0.5,-0.5) + 0.5;
        if clip.w<=0 || clip.z<0 || clip.z>clip.w || any(uv<vec2f(0)) || any(uv>=vec2f(1)) { break; }
        let pixel = vec2i(uv*frame.viewport.xy);
        let z = textureLoad(depth,pixel,0);
        if clip.z/clip.w < z {
            front = true;
        } else if front {
            var lo = t-step/1.18;
            var hi = t;
            for (var j=0; j<4; j++) {
                let mid = (lo+hi)*0.5;
                let c = start+delta*mid;
                let q = vec2i((c.xy/c.w*vec2f(0.5,-0.5)+0.5)*frame.viewport.xy);
                if c.z/c.w<textureLoad(depth,q,0) {lo=mid;} else {hi=mid;}
            }
            let hit = start + delta*hi;
            let coord = (hit.xy/hit.w*vec2f(0.5,-0.5)+0.5)*frame.viewport.xy;
            let difference = distance(position(coord,textureLoad(depth,vec2i(coord),0)),p+ray*hi);
            let edge = min(uv,1.0-uv);
            let fade = smoothstep(0.0,0.08,min(edge.x,edge.y))*(1.0-smoothstep(0.004,0.022,difference));
            let q = vec2i(coord);
            let c = 0.5*textureLoad(color,q,0).rgb + 0.125*(
                textureLoad(color,q+vec2i(1,0),0).rgb + textureLoad(color,q-vec2i(1,0),0).rgb +
                textureLoad(color,q+vec2i(0,1),0).rgb + textureLoad(color,q-vec2i(0,1),0).rgb);
            return vec4f(c,fade);
        }
        step *= 1.18;
        t += step;
        if t>1.5 {break;}
    }
    return vec4f(0);
}

@fragment fn composite(@builtin(position) frag: vec4f) -> @location(0) vec4f {
    let pixel = vec2i(frag.xy);
    let base = textureLoad(color,pixel,0);
    let z = textureLoad(depth,pixel,0);
    let surface = textureLoad(material,pixel,0);
    let raw = surface.xyz*2.0-1.0;
    if z>=1.0 || abs(dot(raw,raw)-1.0)>0.08 { return base; }
    let p = position(frag.xy,z);
    let n = normalize(raw);
    let metres = distance(p,position(frag.xy+vec2f(1,0),z));
    var result = base.rgb;
    if frame.world.w>0 && surface.w>0.015 {
        let v = normalize(position(frag.xy,0.0)-p);
        let hit = reflection(p+n*max(0.0005,metres*0.6), reflect(-v,n), metres);
        result = mix(result, hit.rgb, hit.a*surface.w);
    }
    if frame.world.z>0 { result *= ambient(frag.xy,p,n,metres); }
    return vec4f(result,base.a);
}
