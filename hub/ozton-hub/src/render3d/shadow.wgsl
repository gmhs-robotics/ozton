struct ShadowUniforms {
    light_view_proj: mat4x4<f32>,
};
@group(0) @binding(0) var<uniform> shadow: ShadowUniforms;

@vertex
fn vs_shadow_static(
    @location(0) pos: vec3<f32>,
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
) -> @builtin(position) vec4<f32> {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    return shadow.light_view_proj * (model * vec4<f32>(pos, 1.0));
}

@vertex
fn vs_shadow_dynamic(
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
) -> @builtin(position) vec4<f32> {
    if dot(normal, normal) < 0.0025 {
        return vec4<f32>(2.0, 2.0, 2.0, 1.0);
    }
    return shadow.light_view_proj * vec4<f32>(pos, 1.0);
}
