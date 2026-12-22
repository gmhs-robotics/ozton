#include "GPSJunctions.h"

namespace {

constant uint kRingSize = 2 * kGPSRefWindowRadius + 1;

enum class ColumnEvidence : uint { unreadable, matching, conflicting };

inline float median3(float a, float b, float c) {
    return max(min(a, b), min(max(a, b), c));
}

struct ColumnSample {
    float top;
    float bot;
    float dark;
    float light;
    float sep;
    float spread;
    bool opticsOK;
    bool clipped;
    bool refCandidate;
};

ColumnSample sampleStripColumn(texture2d<half, access::sample> luma, float3 topCenter,
                               float3 column, float3 row, float4 K) {
    ColumnSample s = {};
    float2 a, b, left, right;
    if (!projectGPSPoint(topCenter + 0.5f * row, K, a) ||
        !projectGPSPoint(topCenter + 1.5f * row, K, b) ||
        !projectGPSPoint(topCenter + row - 0.5f * column, K, left) ||
        !projectGPSPoint(topCenter + row + 0.5f * column, K, right)) return s;

    float rowPx = distance(a, b);
    float colPx = distance(left, right);
    // Keep both rows and neighboring columns optically resolved.
    if (rowPx < 1.0f || colPx < 1.0f || !inImage(luma, a) || !inImage(luma, b)) return s;

    s.opticsOK = true;
    if (colPx >= 3.0f) {
        float2 t0, t2, b0, b2;
        if (projectGPSPoint(topCenter - 0.18f * column + 0.5f * row, K, t0) &&
            projectGPSPoint(topCenter + 0.18f * column + 0.5f * row, K, t2) &&
            projectGPSPoint(topCenter - 0.18f * column + 1.5f * row, K, b0) &&
            projectGPSPoint(topCenter + 0.18f * column + 1.5f * row, K, b2) &&
            inImage(luma, t0) && inImage(luma, t2) && inImage(luma, b0) && inImage(luma, b2)) {
            float tv0 = lumaAt(luma, t0), tv1 = lumaAt(luma, a), tv2 = lumaAt(luma, t2);
            float bv0 = lumaAt(luma, b0), bv1 = lumaAt(luma, b), bv2 = lumaAt(luma, b2);
            s.top = median3(tv0, tv1, tv2);
            s.bot = median3(bv0, bv1, bv2);
            float topSpread = max(tv0, max(tv1, tv2)) - min(tv0, min(tv1, tv2));
            float botSpread = max(bv0, max(bv1, bv2)) - min(bv0, min(bv1, bv2));
            s.spread = max(topSpread, botSpread);
        } else {
            s.top = lumaAt(luma, a);
            s.bot = lumaAt(luma, b);
        }
    } else {
        s.top = lumaAt(luma, a);
        s.bot = lumaAt(luma, b);
    }

    s.dark = min(s.top, s.bot);
    s.light = max(s.top, s.bot);
    s.sep = s.light - s.dark;
    s.clipped = (s.dark >= kGPSClippedHigh) || (s.light <= kGPSClippedLow);
    s.refCandidate = !s.clipped && s.sep >= kGPSNoiseFloor &&
                     s.spread <= kGPSMaxIntraCellSpreadRatio * s.sep;
    return s;
}

// Fits a local 1D linear brightness model for dark(dx) and light(dx) across one bounded
// half-window excluding the target column (dx = 0). Handles illumination ramps without
// flat-mean bias and tracks sharp shadow cliffs cleanly when both sides are tested.
LocalContrastModel fitHalfWindow(thread const ColumnSample *ring, uint columnCount,
                                 int center, int startOffset, int endOffset) {
    LocalContrastModel model = {};
    float n = 0, sx = 0, sxx = 0;
    float sd = 0, sxd = 0, sl = 0, sxl = 0;
    float minD = 1.0f, maxD = 0.0f, minL = 1.0f, maxL = 0.0f;
    for (int dx = startOffset; dx <= endOffset; ++dx) {
        int j = center + dx;
        if (j < 0 || j >= int(columnCount)) continue;
        ColumnSample s = ring[uint(j) % kRingSize];
        if (!s.refCandidate) continue;
        float x = float(dx);
        n += 1.0f;
        sx += x;
        sxx += x * x;
        sd += s.dark;
        sxd += x * s.dark;
        sl += s.light;
        sxl += x * s.light;
        minD = min(minD, s.dark);
        maxD = max(maxD, s.dark);
        minL = min(minL, s.light);
        maxL = max(maxL, s.light);
    }
    if (n < float(kGPSMinRefNeighbors)) return model;
    float det = n * sxx - sx * sx;
    float darkHat, lightHat;
    if (det >= 1.0f) {
        float slopeD = (n * sxd - sx * sd) / det;
        float slopeL = (n * sxl - sx * sl) / det;
        darkHat = (sd - slopeD * sx) / n;
        lightHat = (sl - slopeL * sx) / n;
        // Clamp extrapolation modestly around the observed half-window envelope so a
        // single outlier cannot blow up the predicted level at dx = 0.
        darkHat = clamp(darkHat, minD - 0.15f, maxD + 0.15f);
        lightHat = clamp(lightHat, minL - 0.15f, maxL + 0.15f);
    } else {
        darkHat = sd / n;
        lightHat = sl / n;
    }
    darkHat = clamp(darkHat, 0.0f, 1.0f);
    lightHat = clamp(lightHat, 0.0f, 1.0f);
    float sep = lightHat - darkHat;
    if (sep < kGPSMinLocalSep) return model;
    model.dark = darkHat;
    model.light = lightHat;
    model.sep = sep;
    model.mid = 0.5f * (darkHat + lightHat);
    model.valid = true;
    return model;
}

LocalContrastModel selectLocalModel(thread const ColumnSample *ring, uint columnCount,
                                    int center, ColumnSample target) {
    LocalContrastModel left = fitHalfWindow(ring, columnCount, center, -kGPSRefWindowRadius, -1);
    LocalContrastModel right = fitHalfWindow(ring, columnCount, center, 1, kGPSRefWindowRadius);
    if (!left.valid) return right;
    if (!right.valid) return left;
    float errL = abs(target.dark - left.dark) + abs(target.light - left.light);
    float errR = abs(target.dark - right.dark) + abs(target.light - right.light);
    return errL <= errR ? left : right;
}

// Polarity-agnostic classification against the local black/white reference model.
// Never uses expectedDarkTop to choose the threshold or bias readability.
ColumnEvidence classifyColumn(ColumnSample s, LocalContrastModel model, bool expectedDarkTop,
                              float relativeContrastBar) {
    if (!s.opticsOK || s.clipped || !model.valid) return ColumnEvidence::unreadable;
    float rawDiff = s.bot - s.top;
    float absDiff = abs(rawDiff);
    float minDiff = max(kGPSNoiseFloor, relativeContrastBar * model.sep);
    if (absDiff < minDiff) return ColumnEvidence::unreadable;
    if (s.spread > kGPSMaxIntraCellSpreadRatio * absDiff) return ColumnEvidence::unreadable;
    // Reject glare streaks where both rows sit on the same side of the local envelope.
    if (s.light < model.dark + 0.25f * model.sep || s.dark > model.light - 0.25f * model.sep) {
        return ColumnEvidence::unreadable;
    }
    return (rawDiff > 0.0f) == expectedDarkTop ? ColumnEvidence::matching : ColumnEvidence::conflicting;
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
