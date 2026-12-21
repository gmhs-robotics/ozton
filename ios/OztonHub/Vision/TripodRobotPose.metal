#include "FieldVision.h"

struct RobotFitInput {
    float4 eye;
    float4 forward;
    float4 up;
    float4 mount;     // black edge size, height, center right, center forward
    float4 mountYaw;
    uint4 identity;   // tag ID and selected observation count
};

struct RobotFitOutput {
    float4 pose;      // x, y, heading, confidence
    float4 residual;  // RMS pixels, validity
};

kernel void tripodRobotPose(constant FrameParameters &frame [[buffer(0)]],
                            constant RobotFitInput &anchor [[buffer(1)]],
                            device const LandmarkObservation *tags [[buffer(2)]],
                            device RobotFitOutput &result [[buffer(3)]]) {
    result.residual = 0;
    const float4 K = frame.intrinsics;
    float edge = anchor.mount.x, height = anchor.mount.y;
    if (min(K.x, K.y) <= 0 || edge <= 0 || height <= 0 || anchor.eye.z <= height) return;
    uint firstTag = kGPSSlotsPerStrip * frame.counts.z;
    uint found = anchor.identity.y;
    for (uint i = firstTag; i < anchor.identity.y; ++i) {
        if (tags[i].identity.x != 4 || tags[i].identity.z != anchor.identity.x) continue;
        if (found != anchor.identity.y) return;
        found = i;
    }
    if (found == anchor.identity.y) return;

    float3 right = cross(anchor.forward.xyz, anchor.up.xyz);
    float2 plane[4];
    float grazing = 1;
    float minimumEdgePixels = INFINITY;
    for (uint k = 0; k < 4; ++k) {
        float2 pixel = tags[found].image[k];
        minimumEdgePixels = min(minimumEdgePixels, distance(pixel, tags[found].image[(k + 1) & 3]));
        float2 normalized = (pixel - K.zw) / K.xy;
        float3 ray = normalize(anchor.forward.xyz + normalized.x * right - normalized.y * anchor.up.xyz);
        if (!all(isfinite(ray)) || ray.z >= -0.12f) return;
        grazing = min(grazing, -ray.z);
        plane[k] = anchor.eye.xy + ray.xy * ((height - anchor.eye.z) / ray.z);
    }
    if (minimumEdgePixels < 16) return;

    // Orthogonal Procrustes for a known-size square in the horizontal plane.
    float2 center = (plane[0] + plane[1] + plane[2] + plane[3]) * 0.25f;
    float2 horizontal = plane[1] + plane[2] - plane[0] - plane[3];
    float2 vertical = plane[0] + plane[1] - plane[2] - plane[3];
    if (cross2(horizontal, vertical) <= 0) return;
    float2 direction = horizontal + float2(vertical.y, -vertical.x);
    if (length_squared(direction) <= edge * edge) return;
    float2 axis = normalize(direction);
    float2 top = float2(-axis.y, axis.x);
    float2 offsets[4] = {-axis + top, axis + top, axis - top, -axis - top};
    float planeError = 0;
    float pixelError = 0;
    for (uint k = 0; k < 4; ++k) {
        float2 xy = center + (edge * 0.5f) * offsets[k];
        planeError += length_squared(plane[k] - xy);
        float3 d = float3(xy, height) - anchor.eye.xyz;
        float z = dot(d, anchor.forward.xyz);
        if (z <= 0) return;
        float2 projection = K.xy * float2(dot(d, right), -dot(d, anchor.up.xyz)) / z + K.zw;
        pixelError += length_squared(tags[found].image[k] - projection);
    }
    float rms = sqrt(pixelError * 0.25f);
    float relativeError = sqrt(planeError * 0.25f) / edge;
    if (!isfinite(rms) || rms > 2.5f || relativeError > 0.10f) return;
    float yaw = atan2(-top.x, top.y) - anchor.mountYaw.x;
    // Float's nearest representation of pi rounds above the inclusive wire limit.
    constexpr float piInsideWireRange = 0x1.921fb4p+1f;
    float heading = clamp(atan2(sin(yaw), cos(yaw)), -piInsideWireRange, piInsideWireRange);
    float2 forward = float2(-sin(heading), cos(heading));
    float2 chassisRight = float2(forward.y, -forward.x);
    float2 origin = center - anchor.mount.z * chassisRight - anchor.mount.w * forward;
    if (!all(isfinite(origin))) return;

    float quality = min(grazing, min(1 - rms / 2.5f, 1 - relativeError / 0.10f));
    result.pose = float4(origin, heading, clamp(quality, 0.0f, 1.0f));
    result.residual = float4(rms, 1, 0, 0);
}
