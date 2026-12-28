struct Face { data: vec4u, material: vec4f }
@group(0) @binding(7) var scene: acceleration_structure;
@group(0) @binding(8) var<storage,read> objects: array<vec2u>;
@group(0) @binding(9) var<storage,read> faces: array<Face>;
@group(0) @binding(10) var history: texture_2d<f32>;

// PCG RXS-M-XS. Keep the sequence stable during motion to avoid flicker.
var<private> seed: u32;
fn random() -> f32 {
    seed = seed * 747796405u + 2891336453u;
    let x = ((seed >> ((seed >> 28u) + 4u)) ^ seed) * 277803737u;
    return f32(((x >> 22u) ^ x) >> 8u) / 16777216.0;
}

fn basis(n: vec3f) -> mat3x3f {
    let axis = select(vec3f(0,0,1),vec3f(1,0,0),abs(n.z)>0.99);
    let t = normalize(cross(axis,n));
    return mat3x3f(t,cross(n,t),n);
}

fn occluded(p: vec3f, l: vec3f) -> bool {
    var q: ray_query;
    // Terminate on first hit. All BLAS geometry is opaque.
    rayQueryInitialize(&q,scene,RayDesc(4u,255u,0.0,1e5,p,l));
    rayQueryProceed(&q);
    return rayQueryGetCommittedIntersection(&q).kind != 0u;
}

struct Sample {
    @location(0) light: vec4f,
    @location(1) guide: vec4f,
    @builtin(frag_depth) depth: f32,
}

fn integrate(pixel: vec4f) -> Sample {
    let uv = pixel.xy / frame.viewport.xy;
    let ndc = uv*vec2f(2,-2)+vec2f(-1,1);
    let near = frame.inverse_vp * vec4f(ndc,0,1);
    let far = frame.inverse_vp * vec4f(ndc,1,1);
    var origin = near.xyz / near.w;
    var direction = normalize(far.xyz*near.w-near.xyz*far.w);
    var distance = min(1e5,length(far.xyz/max(far.w,1e-8)-origin));
    var weight = vec3f(1);
    var light = vec3f(0);
    var result = Sample(vec4f(0),vec4f(0),1.0);
    let flags = u32(frame.camera_pos.w);
    for (var bounce=0u; bounce<=frame.tracing.y; bounce++) {
        var q: ray_query;
        rayQueryInitialize(&q,scene,RayDesc(0u,255u,0.0,distance,origin,direction));
        rayQueryProceed(&q);
        let hit = rayQueryGetCommittedIntersection(&q);
        if hit.kind == 0u {
            if bounce == 0u {
                light = backdrop(pixel);
                if frame.world.x == 0.0 { light = pow(frame.background.rgb,vec3f(2.2))/frame.world.y; }
            } else {
                light += weight * studio(direction,0.0);
            }
            break;
        }
        let object = objects[hit.instance_index];
        let face = faces[object.x + hit.primitive_index];
        let position = origin + direction * hit.t;
        let bc = hit.barycentrics;
        let local_n = unpack4x8snorm(face.data.x).xyz * (1.0-bc.x-bc.y)
            + unpack4x8snorm(face.data.y).xyz * bc.x + unpack4x8snorm(face.data.z).xyz * bc.y;
        var color = unpack4x8unorm(select(face.data.w,object.y,object.y!=0u)).rgb;
        if bounce == 0u {
            let clip = frame.view_proj * vec4f(position,1);
            result.depth = saturate(clip.z/clip.w);
            result.light.w = hit.t;
        }
        if dot(local_n,local_n)<1e-5 {
            light += weight * pow(color,vec3f(2.2));
            break;
        }
        let inv = hit.world_to_object;
        var n = normalize(local_n * mat3x3f(inv[0],inv[1],inv[2]));
        if dot(n,direction)>0.0 { n = -n; }
        let layer = u32(round(face.material.z));
        var rough = clamp(face.material.y,0.08,1.0);
        if (flags & 1u)!=0u && (layer & 7u)!=0u {
            let local = inv * vec4f(position,1);
            let st = project(local,layer>>3u,abs(local_n))*face.material.w;
            let tile = textureSampleLevel(tiles,tile_sampler,st,i32(layer & 7u),0.0)-vec4f(0.5);
            color *= 1.0+tile.a;
            rough = clamp(rough+tile.b,0.08,1.0);
            n = normalize(n+basis(n)*vec3f(tile.xy,0));
        }
        if bounce == 0u {
            result.guide = vec4f(n*0.5+0.5,dot(color,vec3f(0.21,0.72,0.07)));
        }
        let base = pow(color,vec3f(2.2));
        let metal = saturate(face.material.x);
        let f0 = mix(vec3f(0.04),base,metal);
        let v = -direction;
        let nv = saturate(dot(n,v));
        // Metre-scale surface offset, growing with floating point spacing.
        origin = position + n * max(0.00002,2e-6*length(position));
        distance = 1e5;
        let l = normalize(vec3f(-0.52,0.78,0.36));
        if dot(n,l)>0.0 && (frame.tracing.z==0u || !occluded(origin,l)) {
            let direct = softbox(n,v,l,vec3f(0.80,0.76,0.70),0.18,rough,f0,base*(1.0-metal));
            light += weight * (direct.body+direct.gloss);
        }
        if bounce == frame.tracing.y { break; }
        // Sample a GGX half-vector or cosine-weighted Lambertian direction.
        // Divide by the selected lobe's probability and directional PDF.
        let f = f0+(1.0-f0)*pow(1.0-nv,5.0);
        let glossy = (flags & 2u)!=0u;
        // Weight the lobe choice by reflected energy. Even a dielectric
        // can be predominantly specular when its pigment is very dark.
        let diffuse = base*(1.0-metal)*(1.0-f);
        let luma = vec3f(0.2126,0.7152,0.0722);
        let ratio = dot(f,luma)/max(1e-6,dot(f+diffuse,luma));
        let prob = select(0.0,clamp(ratio,0.05,1.0),glossy);
        let phi = 6.2831853*random();
        let u = random();
        let disk = vec2f(cos(phi),sin(phi));
        if random()<prob {
            let a2 = rough*rough*rough*rough;
            let nh = sqrt((1.0-u)/(1.0+(a2-1.0)*u));
            let h = basis(n)*vec3f(disk*sqrt(max(0.0,1.0-nh*nh)),nh);
            direction = reflect(-v,h);
            let nl = dot(n,direction);
            let vh = saturate(dot(v,h));
            if nl<=0.0 || vh<=0.0 { break; }
            let g = nl*sqrt(nv*nv*(1.0-a2)+a2)+nv*sqrt(nl*nl*(1.0-a2)+a2);
            let fresnel = f0+(1.0-f0)*pow(1.0-vh,5.0);
            weight *= fresnel*(2.0*nl*vh/max(nh*g*prob,1e-6));
        } else {
            direction = basis(n)*vec3f(disk*sqrt(u),sqrt(1.0-u));
            weight *= select(base,diffuse,glossy)/(1.0-prob);
        }
    }
    result.light = vec4f(min(light,vec3f(65504)),result.light.w);
    return result;
}

@fragment fn fs_trace(@builtin(position) p: vec4f) -> Sample {
    let index = u32(p.y)*u32(frame.viewport.x)+u32(p.x);
    let count = frame.tracing.x;
    var total = vec3f(0);
    var first: Sample;
    for (var i=0u; i<frame.tracing.w; i++) {
        seed = index ^ ((count+i)*2654435769u);
        var pixel = p;
        if count+i>0u { pixel = p+vec4f(random()-0.5,random()-0.5,0,0); }
        let path = integrate(pixel);
        if i==0u { first=path; }
        total += path.light.rgb;
    }
    if count>0u { total += textureLoad(history,vec2i(p.xy),0).rgb*f32(count); }
    first.light = vec4f(total/f32(count+frame.tracing.w),first.light.w);
    return first;
}
