#include "GPSVerifiedSpan.h"

// Measure junctions from the seed pose, then verify display spans from the
// refined pose in a separate dispatch. Both passes read the current exposure
// using a bounded local black/white reference model in strip coordinates.
kernel void gpsProjected(texture2d<half, access::sample> luma [[texture(0)]],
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
    uint columnCount = strip.identity.z;
    float3 eye = pose.centerHeading.xyz;
    float3 delta = strip.origin.xyz - eye;
    if (dot(cross(strip.downward.xyz, strip.column.xyz), -delta) <= 0) return;

    float3 forward = pose.forwardRMSE.xyz, up = pose.upInlierRatio.xyz;
    float3x3 cameraFromWorld = transpose(float3x3(cross(forward, up), -up, forward));
    float3 start = cameraFromWorld * delta;
    float3 column = cameraFromWorld * strip.column.xyz;
    float3 row = cameraFromWorld * strip.downward.xyz;
    float4 K = frame.intrinsics;

    // Pre-fill lookahead slice of the bounded 17-column ring buffer so every column
    // is sampled once across both left and right half-windows.
    ColumnSample ring[kRingSize];
    for (uint i = 0; i < min(columnCount, uint(kGPSRefWindowRadius)); ++i) {
        ring[i % kRingSize] = sampleStripColumn(luma, start + (float(i) + 0.5f) * column, column, row, K);
    }

    uint correctionLength = strip.identity.w & 0xFFFFu, codeDistance = strip.identity.w >> 16;
    uint matches = 0, conflicts = 0;
    uint4 coverage = 0;
    uint4 observed = 0;
    for (uint i = 0; i < columnCount; ++i) {
        uint ahead = i + uint(kGPSRefWindowRadius);
        if (ahead < columnCount) {
            ring[ahead % kRingSize] = sampleStripColumn(
                luma, start + (float(ahead) + 0.5f) * column, column, row, K
            );
        }
        ColumnSample current = ring[i % kRingSize];
        LocalContrastModel model = selectLocalModel(ring, columnCount, int(i), current);
        bool expectedDarkTop = code[(strip.identity.y + i) % 510] != 0;
        ColumnEvidence evidence = classifyColumn(current, model, expectedDarkTop, kGPSMinRelativeContrast);
        if (evidence == ColumnEvidence::matching) includeColumns(observed, i, 1);
        matches = (matches << 1) | uint(evidence == ColumnEvidence::matching);
        conflicts = (conflicts << 1) | uint(evidence == ColumnEvidence::conflicting);
        uint length = verifiedWindow(i + 1, matches, conflicts, fitted, correctionLength, codeDistance);
        if (length) includeColumns(coverage, i + 1 - length, length);
    }

    // Reuse established non-repeating phase to extend verified spans into directly
    // measured adjacent columns that meet the stricter confidence and edge gates.
    for (uint i = 1; i < columnCount; ++i) {
        if (!containsColumn(coverage, i - 1) || containsColumn(coverage, i) || !containsColumn(observed, i)) {
            continue;
        }
        if (confirmAdjacentColumn(luma, code, strip.identity.y, i, i - 1, columnCount,
                                  coverage, observed, start, column, row, K)) {
            includeColumns(coverage, i, 1);
        }
    }
    for (int i = int(columnCount) - 2; i >= 0; --i) {
        uint col = uint(i);
        if (!containsColumn(coverage, col + 1) || containsColumn(coverage, col) || !containsColumn(observed, col)) {
            continue;
        }
        if (confirmAdjacentColumn(luma, code, strip.identity.y, col, col + 1, columnCount,
                                  coverage, observed, start, column, row, K)) {
            includeColumns(coverage, col, 1);
        }
    }

    if (!writeOutlines) {
        junctionCounts[index] = measureCoveredJunctions(luma, code, coverage, observed, strip,
                                                        start, column, row, K,
                                                        junctions + index * columnCount);
        return;
    }

    ColumnSpan longest = {}, second = {};
    uint begin = 0;
    for (uint i = 0; i <= columnCount; ++i) {
        if (i < columnCount && containsColumn(coverage, i)) continue;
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
