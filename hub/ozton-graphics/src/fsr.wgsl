// WGSL implementation of FidelityFX Super Resolution 1.0 (EASU + RCAS).
// Algorithm and coefficients from GPUOpen-Effects/FidelityFX-FSR.
// See ../LICENSE-FSR for AMD's license.
@group(0) @binding(0) var source: texture_2d<f32>;

struct Vertex {
    @builtin(position) position: vec4f,
    @location(0) uv: vec2f,
}

@vertex fn fullscreen(@builtin(vertex_index) i: u32) -> Vertex {
    let uv = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
    return Vertex(vec4f(uv * vec2f(2,-2) + vec2f(-1,1), 0, 1), uv);
}

fn pixel(p: vec2i) -> vec3f {
    return textureLoad(source, clamp(p, vec2i(0), vec2i(textureDimensions(source))-1), 0).rgb;
}

// Gradient and strength around each of the four nearest samples.
fn edge(center: f32, a: vec2f, b: vec2f) -> vec3f {
    let slope = b - a;
    let peak = max(abs(b-center), abs(center-a));
    let strength = saturate(abs(slope) / max(peak,vec2f(1e-6)));
    return vec3f(slope, dot(strength,strength));
}

@fragment fn easu(v: Vertex) -> @location(0) vec4f {
    let p = v.uv * vec2f(textureDimensions(source)) - 0.5;
    let f = fract(p);
    let offsets = array<vec2i,12>(
                    vec2i(0,-1),vec2i(1,-1),
        vec2i(-1,0),vec2i(0,0), vec2i(1,0),vec2i(2,0),
        vec2i(-1,1),vec2i(0,1), vec2i(1,1),vec2i(2,1),
                    vec2i(0,2), vec2i(1,2));
    var c: array<vec3f,12>;
    var y: array<f32,12>;
    for(var i=0;i<12;i++){
        c[i]=pixel(vec2i(floor(p))+offsets[i]);
        y[i]=dot(c[i],vec3f(0.5,1,0.5));
    }
    let top=mix(edge(y[3],vec2f(y[2],y[0]),vec2f(y[4],y[7])),
                edge(y[4],vec2f(y[3],y[1]),vec2f(y[5],y[8])),f.x);
    let bottom=mix(edge(y[7],vec2f(y[6],y[3]),vec2f(y[8],y[10])),
                   edge(y[8],vec2f(y[7],y[4]),vec2f(y[9],y[11])),f.x);
    let gradient=mix(top,bottom,f.y);
    var normal=vec2f(1,0);
    if dot(gradient.xy,gradient.xy) >= 1.0/32768.0 { normal=normalize(gradient.xy); }
    let strength=gradient.z*gradient.z*0.25;
    let stretch=1.0/max(abs(normal.x),abs(normal.y));
    let axes=mix(vec2f(1),vec2f(stretch,0.5),strength);
    let lobe=mix(0.5,0.21,strength);
    var sum=vec4f(0);
    for(var i=0;i<12;i++){
        let delta=vec2f(offsets[i])-f;
        let r=axes*vec2f(dot(delta,normal),dot(delta,vec2f(-normal.y,normal.x)));
        let d=min(dot(r,r),1.0/lobe);
        let a=1.0-lobe*d;
        let b=1.0-0.4*d;
        let weight=a*a*(1.5625*b*b-0.5625);
        sum+=vec4f(c[i],1)*weight;
    }
    let lo=min(min(c[3],c[4]),min(c[7],c[8]));
    let hi=max(max(c[3],c[4]),max(c[7],c[8]));
    return vec4f(clamp(sum.rgb/max(sum.a,1e-6),lo,hi),1);
}

@fragment fn rcas(v: Vertex) -> @location(0) vec4f {
    let p=vec2i(v.position.xy);
    let a=pixel(p+vec2i(1,0));
    let b=pixel(p-vec2i(1,0));
    let c=pixel(p+vec2i(0,1));
    let d=pixel(p-vec2i(0,1));
    let center=pixel(p);
    let lo=min(min(a,b),min(c,d));
    let hi=max(max(a,b),max(c,d));
    let dark=min(lo,center)/max(4.0*hi,vec3f(1e-6));
    let bright=(1.0-max(hi,center))/max(4.0*(1.0-lo),vec3f(1e-6));
    let bound=min(dark,bright);
    // Half a stop of attenuation to limit ringing along high-contrast CAD edges.
    let gain=exp2(-0.5)*min(0.1875,min(bound.r,min(bound.g,bound.b)));
    return vec4f((center-gain*(a+b+c+d))/(1.0-4.0*gain),1);
}
