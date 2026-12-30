#include <metal_stdlib>
using namespace metal;

struct MotionVertex { packed_float3 position; uchar4 color; };
struct MotionVarying {
    float4 position [[position]];
    float3 world;
    float4 color;
};

vertex MotionVarying motionVertex(uint id [[vertex_id]], uint instance [[instance_id]],
                                 device const MotionVertex *vertices [[buffer(0)]],
                                 device const uint *instances [[buffer(1)]],
                                 device const float4x4 *poses [[buffer(2)]],
                                 constant float4x4 &camera [[buffer(3)]]) {
    device const uint *record = instances + 17 * instance;
    device const packed_float4 *m = reinterpret_cast<device const packed_float4 *>(record + 1);
    float4x4 local = float4x4(float4(m[0]), float4(m[1]), float4(m[2]), float4(m[3]));
    float4 world = poses[record[0]] * local * float4(float3(vertices[id].position), 1.0);
    return {camera * world, world.xyz, float4(vertices[id].color) / 255.0};
}

fragment half4 motionFragment(MotionVarying in [[stage_in]]) {
    float3 n = normalize(cross(dfdy(in.world), dfdx(in.world)));
    float sunlight = max(0.0, dot(n, normalize(float3(-0.4, 1, 0.5))));
    float light = 0.54 + 0.10 * n.y + 0.36 * sunlight;
    return half4(half3(in.color.rgb * light), half(in.color.a));
}
