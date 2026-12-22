#ifndef GPSVerifiedSpan_h
#define GPSVerifiedSpan_h
#include "GPSContrast.h"

namespace {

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

// Reuses the already-established non-repeating phase to extend a verified span outward
// one genuinely measured column at a time. Requires a stricter normalized contrast bar
// against adjacent verified columns AND verifies contrasting horizontal edge transitions
// whenever the code bit flips. Never crosses unreadable, clipped, or conflicting cells.
bool confirmAdjacentColumn(texture2d<half, access::sample> luma, device const uchar *code,
                           uint phase, uint candidateCol, uint verifiedCol, uint columnCount,
                           uint4 coverage, uint4 observed,
                           float3 start, float3 column, float3 row, float4 K) {
    int dir = candidateCol > verifiedCol ? -1 : 1;
    float n = 0, sx = 0, sxx = 0, sd = 0, sxd = 0, sl = 0, sxl = 0;
    float minD = 1.0f, maxD = 0.0f, minL = 1.0f, maxL = 0.0f;
    for (int step = 1; step <= kGPSRefWindowRadius; ++step) {
        int j = int(candidateCol) + dir * step;
        if (j < 0 || j >= int(columnCount)) break;
        if (!containsColumn(coverage, uint(j)) || !containsColumn(observed, uint(j))) continue;
        ColumnSample ref = sampleStripColumn(luma, start + (float(j) + 0.5f) * column, column, row, K);
        if (!ref.refCandidate) continue;
        float x = float(dir * step);
        n += 1.0f;
        sx += x;
        sxx += x * x;
        sd += ref.dark;
        sxd += x * ref.dark;
        sl += ref.light;
        sxl += x * ref.light;
        minD = min(minD, ref.dark);
        maxD = max(maxD, ref.dark);
        minL = min(minL, ref.light);
        maxL = max(maxL, ref.light);
    }
    if (n < float(kGPSMinRefNeighbors)) return false;
    float det = n * sxx - sx * sx;
    float darkHat, lightHat;
    if (det >= 1.0f) {
        float slopeD = (n * sxd - sx * sd) / det;
        float slopeL = (n * sxl - sx * sl) / det;
        darkHat = clamp((sd - slopeD * sx) / n, minD - 0.15f, maxD + 0.15f);
        lightHat = clamp((sl - slopeL * sx) / n, minL - 0.15f, maxL + 0.15f);
    } else {
        darkHat = sd / n;
        lightHat = sl / n;
    }
    LocalContrastModel model = {clamp(darkHat, 0.0f, 1.0f), clamp(lightHat, 0.0f, 1.0f), 0, 0, false};
    model.sep = model.light - model.dark;
    if (model.sep < kGPSMinLocalSep) return false;
    model.mid = 0.5f * (model.dark + model.light);
    model.valid = true;

    ColumnSample target = sampleStripColumn(luma, start + (float(candidateCol) + 0.5f) * column, column, row, K);
    bool darkCandidate = code[(phase + candidateCol) % 510] != 0;
    if (classifyColumn(target, model, darkCandidate, kGPSAdjacentRelativeContrast) != ColumnEvidence::matching) {
        return false;
    }
    bool darkVerified = code[(phase + verifiedCol) % 510] != 0;
    if (darkCandidate != darkVerified) {
        // Verify genuine contrasting horizontal transitions on both rows at the boundary.
        float3 cTopA = start + (float(verifiedCol) + 0.5f) * column + 0.5f * row;
        float3 cTopB = start + (float(candidateCol) + 0.5f) * column + 0.5f * row;
        float2 pTopA, pTopB, pBotA, pBotB, edgeTop, edgeBot;
        if (!projectGPSPoint(cTopA, K, pTopA) || !projectGPSPoint(cTopB, K, pTopB) ||
            !projectGPSPoint(cTopA + row, K, pBotA) || !projectGPSPoint(cTopB + row, K, pBotB)) {
            return false;
        }
        float topPolarity = darkVerified ? 1.0f : -1.0f;
        if (!measureCodeEdge(luma, pTopA, pTopB, topPolarity, model, edgeTop) ||
            !measureCodeEdge(luma, pBotA, pBotB, -topPolarity, model, edgeBot)) {
            return false;
        }
    }
    return true;
}

uint measureCoveredJunctions(texture2d<half, access::sample> luma, device const uchar *code,
                             uint4 coverage, uint4 observed, StripLandmark strip,
                             float3 start, float3 column, float3 row, float4 K,
                             device GPSJunction *points) {
    uint phase = strip.identity.y;
    uint count = 0;
    for (uint i = 1; i < strip.identity.z; ++i) {
        // Both neighboring columns must be phase-confirmed (coverage) AND directly
        // measured in the current frame (observed) — never count erasures or inferred
        // cells as observed junction evidence.
        if (!containsColumn(coverage, i - 1) || !containsColumn(coverage, i) ||
            !containsColumn(observed, i - 1) || !containsColumn(observed, i)) continue;
        bool darkTopLeft = code[(phase + i - 1) % 510] != 0;
        if (darkTopLeft == (code[(phase + i) % 510] != 0)) continue;

        ColumnSample left = sampleStripColumn(luma, start + (float(i - 1) + 0.5f) * column, column, row, K);
        ColumnSample right = sampleStripColumn(luma, start + (float(i) + 0.5f) * column, column, row, K);
        if (!left.opticsOK || !right.opticsOK || left.clipped || right.clipped) continue;
        float refDark = 0.5f * (left.dark + right.dark);
        float refLight = 0.5f * (left.light + right.light);
        float refSep = refLight - refDark;
        LocalContrastModel model = {refDark, refLight, refSep, 0.5f * (refDark + refLight),
                                    refSep >= kGPSMinLocalSep};
        if (!model.valid) continue;

        float3 center = start + float(i) * column + row;
        float2 seed, image;
        if (!projectGPSPoint(center, K, seed) ||
            !measureJunction(luma, center, column, row, K, darkTopLeft, model, image) ||
            distance(seed, image) > kPoseInlierPx) continue;
        float4 world = strip.origin + float(i) * strip.column + strip.downward;
        points[count++] = {world, image};
    }
    return count;
}

} // namespace
#endif
