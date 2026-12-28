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

fn bounce_light(n: vec3f) -> vec3f {
    return world_light(n,frame.ambient.rgb * (1.0 + 0.25 * n.y));
}

fn diffuse_lighting(n: vec3f, albedo: vec3f, shadow: f32) -> vec3f {
    var irradiance = bounce_light(n);
    for (var i = 0u; i < u32(frame.ambient.w); i++) {
        let panel = frame.panels[i];
        let cosine = max(0.0, dot(n, panel.direction.xyz));
        irradiance += panel.color.rgb * panel.color.w * cosine * select(1.0, shadow, i == 0u);
    }
    return frame.world.y * albedo * irradiance;
}

fn studio_lighting(n: vec3<f32>, v: vec3<f32>, linear: vec3<f32>, metal: f32,
                   rough: f32, f0: vec3<f32>, shadow: f32, reflections: bool) -> Lighting {
    let diffuse = linear * (1.0 - metal);
    var direct = vec3f(0);
    var gloss = vec3f(0);
    for (var i = 0u; i < u32(frame.ambient.w); i++) {
        let panel = frame.panels[i];
        let visibility = select(1.0,shadow,i == 0u);
        let source = softbox(n,v,panel.direction.xyz,
            panel.color.rgb * panel.color.w * visibility, panel.direction.w, rough, f0, diffuse);
        direct += source.body;
        gloss += source.gloss;
    }
    let bounce = bounce_light(n);
    var ambient = bounce * linear;
    if reflections {
        let grazing = pow(1.0 - clamp(dot(n, v), 0.0, 1.0), 5.0);
        let f = f0 + (max(vec3(1.0 - rough), f0) - f0) * grazing;
        ambient = bounce * diffuse * (vec3(1.0) - f)
            + studio(reflect(-v, n), rough) * f * mix(0.48, 0.75, shadow);
    }
    return Lighting(frame.world.y * (ambient + direct), frame.world.y * gloss);
}

// Compress only the shoulder and scale RGB together to retain the CAD finish hue.
fn display_studio(light: vec3<f32>) -> vec3<f32> {
    let peak = max(light.r, max(light.g, light.b));
    let shoulder = max(peak - 0.7, 0.0);
    let mapped = min(peak, 0.7) + 0.3 * shoulder / (0.3 + shoulder);
    return pow(max(light, vec3(0.0)) * (mapped / max(peak, 1e-6)), vec3(1.0 / 2.2));
}
