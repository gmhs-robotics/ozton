#include "FieldGPSJunctions.h"

namespace {

enum class ColumnEvidence : uint { unreadable, matching, conflicting };

ColumnEvidence readColumn(texture2d<half, access::sample> luma, float3 top, float3 column, float3 row,
                          float4 K, bool darkTop) {
    float2 a, b, left, right;
    if (!projectGPSPoint(top + 0.5f * row, K, a) || !projectGPSPoint(top + 1.5f * row, K, b) ||
        !projectGPSPoint(top + row - 0.5f * column, K, left) ||
        !projectGPSPoint(top + row + 0.5f * column, K, right)) return ColumnEvidence::unreadable;
    // Keep both rows and neighboring columns optically resolved.
    if (distance(a, b) < 1.0f || distance(left, right) < 1.0f ||
        !inImage(luma, a) || !inImage(luma, b)) return ColumnEvidence::unreadable;
    float contrast = lumaAt(luma, b) - lumaAt(luma, a);
    if (abs(contrast) < kGPSMinCodeContrast) return ColumnEvidence::unreadable;
    return (contrast > 0) == darkTop ? ColumnEvidence::matching : ColumnEvidence::conflicting;
}

uint verifiedWindow(uint columns, uint matches, uint conflicts, bool fitted,
                    uint correctionLength, uint codeDistance) {
    if (!(matches & 1u) || columns < kGPSMinCodeBits) return 0;
    const uint exactStart = 1u << (kGPSMinCodeBits - 1);
    const uint exactMask = (exactStart << 1) - 1;
    uint length = 0;
    if ((matches & exactStart) &&
        kGPSMinCodeBits - popcount(matches & exactMask) <= (fitted ? kGPSMaxCodeErrors : 0)) {
        length = kGPSMinCodeBits;
    }

    // Use a longer word for partial visibility. Bound errors and erasures by
    // the actual distance to every other registered word of the same length.
    if (!codeDistance || columns < correctionLength) return length;
    uint correctionMask = ~0u >> (32 - correctionLength);
    uint correctionStart = 1u << (correctionLength - 1);
    if (!(matches & correctionStart)) return length;
    uint wrong = popcount(conflicts & correctionMask);
    uint unreadable = correctionLength - wrong - popcount(matches & correctionMask);
    return 2 * wrong + unreadable < codeDistance ? correctionLength : length;
}

struct ColumnSpan {
    uint begin, end;
};

uint spanLength(ColumnSpan span) { return span.end - span.begin; }

// The registered format has 127 columns. Apply the union of windows before
// measuring so an overlapping corrected word cannot contribute a point twice.
void includeColumns(thread uint4 &coverage, uint begin, uint length) {
    while (length) {
        uint offset = begin % 32;
        uint take = min(32 - offset, length);
        coverage[begin / 32] |= (~0u >> (32 - take)) << offset;
        begin += take;
        length -= take;
    }
}

bool containsColumn(uint4 coverage, uint index) {
    return (coverage[index / 32] & (1u << (index % 32))) != 0;
}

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

uint measureCoveredJunctions(texture2d<half, access::sample> luma, device const uchar *code,
                             uint4 coverage, StripLandmark strip, float3 start, float3 column,
                             float3 row, float4 K, device GPSJunction *points) {
    uint phase = strip.identity.y;
    uint count = 0;
    for (uint i = 1; i < strip.identity.z; ++i) {
        if (!containsColumn(coverage, i - 1) || !containsColumn(coverage, i)) continue;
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
    return count;
}

} // namespace

// Measure junctions from the seed pose, then verify display spans from the
// refined pose in a separate dispatch. Both passes read the current exposure.
kernel void fieldGPSProjected(texture2d<half, access::sample> luma [[texture(0)]],
                              constant FrameParameters &frame [[buffer(0)]],
                              device const StripLandmark *strips [[buffer(1)]],
                              device const uchar *code [[buffer(2)]],
                              device const PoseResult &pose [[buffer(3)]],
                              device VerifiedStrip *verified [[buffer(4)]],
                              device GPSJunction *junctions [[buffer(5)]],
                              device uint *junctionCounts [[buffer(6)]],
                              constant uint &writeOutlines [[buffer(7)]],
                              uint index [[thread_position_in_grid]]) {
    uint firstSlot = kGPSSlotsPerStrip * index;
    if (writeOutlines) {
        verified[firstSlot].span.x = 0;
        verified[firstSlot + 1].span.x = 0;
    } else {
        junctionCounts[index] = 0;
    }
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

    uint correctionLength = strip.identity.w & 0xFFFFu, codeDistance = strip.identity.w >> 16;
    uint matches = 0, conflicts = 0;
    uint4 coverage = 0;
    for (uint i = 0; i < strip.identity.z; ++i) {
        float3 cell = start + (float(i) + 0.5f) * column;
        ColumnEvidence evidence = readColumn(luma, cell, column, row, K, code[(strip.identity.y + i) % 510] != 0);
        matches = (matches << 1) | uint(evidence == ColumnEvidence::matching);
        conflicts = (conflicts << 1) | uint(evidence == ColumnEvidence::conflicting);
        uint length = verifiedWindow(i + 1, matches, conflicts, fitted, correctionLength, codeDistance);
        if (length) includeColumns(coverage, i + 1 - length, length);
    }

    if (!writeOutlines) {
        junctionCounts[index] = measureCoveredJunctions(luma, code, coverage, strip, start, column, row, K,
                                                        junctions + index * strip.identity.z);
        return;
    }

    ColumnSpan longest = {}, second = {};
    uint begin = 0;
    for (uint i = 0; i <= strip.identity.z; ++i) {
        if (i < strip.identity.z && containsColumn(coverage, i)) continue;
        ColumnSpan span = {begin, i};
        retainSpan(span, longest, second);
        begin = i + 1;
    }

    if (spanLength(second) && second.begin < longest.begin) {
        ColumnSpan later = longest;
        longest = second;
        second = later;
    }
    writeOutline(verified[firstSlot], strip.identity.x, longest, start, column, row, K);
    writeOutline(verified[firstSlot + 1], strip.identity.x, second, start, column, row, K);
}
