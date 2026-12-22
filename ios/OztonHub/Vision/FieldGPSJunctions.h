#ifndef FieldGPSJunctions_h
#define FieldGPSJunctions_h
#include "FieldVision.h"

namespace {

bool projectGPSPoint(float3 cameraPoint, float4 K, thread float2 &pixel) {
    if (!all(isfinite(cameraPoint)) || cameraPoint.z <= 0.03f) return false;
    pixel = K.xy * cameraPoint.xy / cameraPoint.z + K.zw;
    return all(isfinite(pixel));
}

bool measureCodeEdge(texture2d<half, access::sample> luma, float2 a, float2 b,
                     float polarity, thread float2 &edge) {
    if (!inImage(luma, a) || !inImage(luma, b) || distance(a, b) < 1.0f) return false;
    float start = polarity * lumaAt(luma, a), end = polarity * lumaAt(luma, b);
    if (end - start < kGPSMinCodeContrast) return false;

    // Locate the half-contrast edge within this cell. Polarity distinguishes
    // the expected black-to-white transition from nearby edges in the frame.
    float middle = 0.5f * (start + end);
    for (uint i = 0; i < 4; ++i) {
        float2 sample = 0.5f * (a + b);
        if (polarity * lumaAt(luma, sample) < middle) a = sample;
        else b = sample;
    }
    edge = 0.5f * (a + b);
    return true;
}

bool measureJunction(texture2d<half, access::sample> luma, float3 center, float3 column, float3 row,
                     float4 K, bool darkTopLeft, thread float2 &point) {
    // Use the middle of each of the four known code cells as a bracket for
    // both real edges. Intersect the measured edges at the code junction.
    float3 x = 0.5f * column, y = 0.5f * row;
    float2 tl, tr, bl, br;
    if (!projectGPSPoint(center - x - y, K, tl) || !projectGPSPoint(center + x - y, K, tr) ||
        !projectGPSPoint(center - x + y, K, bl) || !projectGPSPoint(center + x + y, K, br)) return false;

    float polarity = darkTopLeft ? 1.0f : -1.0f;
    float2 left, right, top, bottom;
    if (!measureCodeEdge(luma, tl, bl, polarity, left) ||
        !measureCodeEdge(luma, tr, br, -polarity, right) ||
        !measureCodeEdge(luma, tl, tr, polarity, top) ||
        !measureCodeEdge(luma, bl, br, -polarity, bottom)) return false;

    float2 horizontal = right - left, vertical = bottom - top, delta = top - left;
    float determinant = cross2(horizontal, vertical);
    if (abs(determinant) < 1e-4f) return false;
    float u = cross2(delta, vertical) / determinant, v = cross2(delta, horizontal) / determinant;
    if (u < 0 || u > 1 || v < 0 || v > 1) return false;
    point = left + u * horizontal;
    return true;
}

} // namespace
#endif
