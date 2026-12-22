#include "FieldGPSJunctions.h"

namespace {

bool matchesColumn(texture2d<half, access::sample> luma, float3 top, float3 column, float3 row,
                   float4 K, bool darkTop) {
    float2 a, b, left, right;
    if (!projectGPSPoint(top + 0.5f * row, K, a) || !projectGPSPoint(top + 1.5f * row, K, b) ||
        !projectGPSPoint(top + row - 0.5f * column, K, left) ||
        !projectGPSPoint(top + row + 0.5f * column, K, right)) return false;
    // Keep both rows and neighboring columns optically resolved.
    if (distance(a, b) < 1.0f || distance(left, right) < 1.0f ||
        !inImage(luma, a) || !inImage(luma, b)) return false;
    return (darkTop ? 1.0f : -1.0f) * (lumaAt(luma, b) - lumaAt(luma, a)) >= kGPSMinCodeContrast;
}

struct ColumnSpan {
    uint begin, end;
};

uint spanLength(ColumnSpan span) { return span.end - span.begin; }

void retainSpan(ColumnSpan span, thread ColumnSpan &longest, thread ColumnSpan &second) {
    if (spanLength(span) > spanLength(longest)) {
        second = longest;
        longest = span;
    } else if (spanLength(span) > spanLength(second)) {
        second = span;
    }
}

void writeOutline(device VerifiedStrip &output, uint id, ColumnSpan span,
                  float3 start, float3 column, float3 row, float4 K) {
    if (!spanLength(span)) return;
    float3 a = start + float(span.begin) * column;
    float3 b = start + float(span.end) * column;
    float2 quad[4];
    if (!projectGPSPoint(a, K, quad[0]) || !projectGPSPoint(b, K, quad[1]) ||
        !projectGPSPoint(b + 2 * row, K, quad[2]) || !projectGPSPoint(a + 2 * row, K, quad[3])) return;
    for (uint i = 0; i < 4; ++i) output.image[i] = quad[i];
    output.span = uint4(id, span.begin, spanLength(span), 0);
}

void measureSpan(texture2d<half, access::sample> luma, device const uchar *code, ColumnSpan span,
                 StripLandmark strip, float3 start, float3 column, float3 row, float4 K,
                 device GPSJunction *points, thread uint &count) {
    uint phase = strip.identity.y;
    for (uint i = span.begin + 1; i < span.end; ++i) {
        bool darkTopLeft = code[(phase + i - 1) % 510] != 0;
        if (darkTopLeft == (code[(phase + i) % 510] != 0)) continue;
        float3 center = start + float(i) * column + row;
        float2 seed, image;
        if (!projectGPSPoint(center, K, seed) ||
            !measureJunction(luma, center, column, row, K, darkTopLeft, image) ||
            distance(seed, image) > kPoseInlierPx) continue;
        float4 world = strip.origin + float(i) * strip.column + strip.downward;
        points[count++] = {world, image};
    }
}

} // namespace

// Trace visible spans of the registered code in the current exposure. Use the
// seed pose for association and locate the junctions independently in pixels.
kernel void fieldGPSProjected(texture2d<half, access::sample> luma [[texture(0)]],
                              constant FrameParameters &frame [[buffer(0)]],
                              device const StripLandmark *strips [[buffer(1)]],
                              device const uchar *code [[buffer(2)]],
                              device const PoseResult &pose [[buffer(3)]],
                              device VerifiedStrip *verified [[buffer(4)]],
                              device GPSJunction *junctions [[buffer(5)]],
                              device uint *junctionCounts [[buffer(6)]],
                              uint index [[thread_position_in_grid]]) {
    uint firstSlot = kGPSSlotsPerStrip * index;
    verified[firstSlot].span.x = 0;
    verified[firstSlot + 1].span.x = 0;
    junctionCounts[index] = 0;
    if (pose.details.x != 1) return;

    ulong mask = ulong(pose.details.z) | (ulong(pose.details.w) << 32);
    const ulong stripSlots = (1ul << kGPSSlotsPerStrip) - 1;
    bool fitted = ((mask >> firstSlot) & stripSlots) != 0;

    StripLandmark strip = strips[index];
    float3 eye = pose.centerHeading.xyz;
    float3 delta = strip.origin.xyz - eye;
    if (dot(cross(strip.downward.xyz, strip.column.xyz), -delta) <= 0) return;

    float3 forward = pose.forwardRMSE.xyz, up = pose.upInlierRatio.xyz;
    float3x3 cameraFromWorld = transpose(float3x3(cross(forward, up), -up, forward));
    float3 start = cameraFromWorld * delta;
    float3 column = cameraFromWorld * strip.column.xyz;
    float3 row = cameraFromWorld * strip.downward.xyz;
    float4 K = frame.intrinsics;

    // An independently fitted wall can use the decoder's error budget. A wall
    // supported only by its projected code requires an exact match.
    uint errorBudget = fitted ? kGPSMaxCodeErrors : 0;
    const uint firstBit = 1u << (kGPSMinCodeBits - 1);
    const uint windowMask = (firstBit << 1) - 1;
    uint history = 0, junctionCount = 0;
    device GPSJunction *stripJunctions = junctions + index * strip.identity.z;
    ColumnSpan current = {}, longest = {}, second = {};
    for (uint i = 0; i < strip.identity.z; ++i) {
        float3 cell = start + (float(i) + 0.5f) * column;
        bool matched = matchesColumn(luma, cell, column, row, K, code[(strip.identity.y + i) % 510] != 0);
        history = ((history << 1) | uint(matched)) & windowMask;
        if (i + 1 < kGPSMinCodeBits || (history & (firstBit | 1u)) != (firstBit | 1u) ||
            kGPSMinCodeBits - popcount(history) > errorBudget) continue;
        uint begin = i + 1 - kGPSMinCodeBits;
        if (begin > current.end) {
            retainSpan(current, longest, second);
            measureSpan(luma, code, current, strip, start, column, row, K, stripJunctions, junctionCount);
            current = {begin, i + 1};
        } else {
            current.end = i + 1;
        }
    }
    retainSpan(current, longest, second);
    measureSpan(luma, code, current, strip, start, column, row, K, stripJunctions, junctionCount);
    junctionCounts[index] = junctionCount;

    if (spanLength(second) && second.begin < longest.begin) {
        ColumnSpan later = longest;
        longest = second;
        second = later;
    }
    writeOutline(verified[firstSlot], strip.identity.x, longest, start, column, row, K);
    writeOutline(verified[firstSlot + 1], strip.identity.x, second, start, column, row, K);
}
