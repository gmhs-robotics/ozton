#ifndef GPSContrast_h
#define GPSContrast_h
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
    float centerContrast;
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
    float centerTop = lumaAt(luma, a), centerBot = lumaAt(luma, b);
    s.centerContrast = centerBot - centerTop;
    s.top = centerTop;
    s.bot = centerBot;
    if (colPx >= 3.0f) {
        float2 t0, t2, b0, b2;
        if (projectGPSPoint(topCenter - 0.18f * column + 0.5f * row, K, t0) &&
            projectGPSPoint(topCenter + 0.18f * column + 0.5f * row, K, t2) &&
            projectGPSPoint(topCenter - 0.18f * column + 1.5f * row, K, b0) &&
            projectGPSPoint(topCenter + 0.18f * column + 1.5f * row, K, b2) &&
            inImage(luma, t0) && inImage(luma, t2) && inImage(luma, b0) && inImage(luma, b2)) {
            float tv0 = lumaAt(luma, t0), tv1 = centerTop, tv2 = lumaAt(luma, t2);
            float bv0 = lumaAt(luma, b0), bv1 = centerBot, bv2 = lumaAt(luma, b2);
            s.top = median3(tv0, tv1, tv2);
            s.bot = median3(bv0, bv1, bv2);
            float topSpread = max(tv0, max(tv1, tv2)) - min(tv0, min(tv1, tv2));
            float botSpread = max(bv0, max(bv1, bv2)) - min(bv0, min(bv1, bv2));
            s.spread = max(topSpread, botSpread);
        }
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

ColumnEvidence readProjectedColumn(thread const ColumnSample *ring, uint columnCount,
                                    uint index, bool expectedDarkTop) {
    ColumnSample s = ring[index % kRingSize];
    if (!s.opticsOK || s.clipped) return ColumnEvidence::unreadable;

    // A clear Manchester pair can sit across a shadow boundary where neither
    // neighboring window describes it. Preserve that direct measurement when
    // the center pair agrees with the wider samples. Word verification still
    // checks the observed polarity against the registered non-repeating code.
    bool centerDarkTop = s.centerContrast > 0.0f;
    if (abs(s.centerContrast) >= kGPSMinCodeContrast && s.sep >= kGPSMinCodeContrast &&
        centerDarkTop == (s.bot > s.top)) {
        return centerDarkTop == expectedDarkTop
            ? ColumnEvidence::matching : ColumnEvidence::conflicting;
    }
    LocalContrastModel model = selectLocalModel(ring, columnCount, int(index), s);
    return classifyColumn(s, model, expectedDarkTop, kGPSMinRelativeContrast);
}

} // namespace
#endif
