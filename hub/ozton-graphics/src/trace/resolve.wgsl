@group(0) @binding(11) var guide: texture_2d<f32>;

@group(0) @binding(12) var primary_depth: texture_depth_2d;
struct Output {
    @location(0) color: vec4f,
    @builtin(frag_depth) depth: f32,
}

// Cross-bilateral filter for single-frame noise. Never feed filtered pixels
// back into the history. Fade to the raw path estimate as it converges.
@fragment fn fs_resolve(@builtin(position) p: vec4f) -> Output {
    let at = vec2i(p.xy);
    let center = textureLoad(history,at,0);
    let samples = f32(frame.tracing.x+frame.tracing.w);
    var rgb = center.rgb;
    if samples<32.0 && center.a>0.0 {
        let surface = textureLoad(guide,at,0);
        var sum = vec4f(0);
        for (var y = -2; y<=2; y++) {
            for (var x = -2; x<=2; x++) {
                let coord = clamp(at+vec2i(x,y),vec2i(0),vec2i(frame.viewport.xy)-1);
                let neighbor = textureLoad(history,coord,0);
                let d = textureLoad(guide,coord,0)-surface;
                let dz = (neighbor.a-center.a)/max(0.001,center.a*0.01);
                let w = exp(-0.25*f32(x*x+y*y)-64.0*dot(d,d)-dz*dz);
                sum += vec4f(neighbor.rgb,1)*w;
            }
        }
        rgb = mix(sum.rgb/sum.w,rgb,smoothstep(1.0,32.0,samples));
    }
    return Output(vec4f(display_studio(rgb*frame.world.y),1),textureLoad(primary_depth,at,0));
}
