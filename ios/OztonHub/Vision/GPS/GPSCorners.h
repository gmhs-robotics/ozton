#ifndef GPSCorners_h
#define GPSCorners_h
#include "GPSDecode.h"

namespace {

// Trace the decoded transition on each row using its known light-to-dark polarity.
// Its image direction can differ from the seam normal when the rail is oblique.
bool refineCorner(texture2d<half, access::sample> luma, float2 seam, float2 tangent,
                  float pitch, float side, float polarity, thread float2 &corner) {
    float2 outward = side * float2(-tangent.y, tangent.x);
    float wide = clamp(pitch * 0.25f, 0.9f, 2.5f);
    float limit = clamp(2.7f * pitch, 6.0f, 85.0f);
    float radius = clamp(pitch * 0.22f, 1.0f, 2.5f);
    float sumD = 0, sumX = 0, sumDD = 0, sumDX = 0, count = 0;
    float slope = 0, offset = 0;
    float previousContrast = 0, previousD = 0, peak = 0;
    for (float distance = 1.5f; distance < limit; distance += 0.75f) {
        float2 row = seam + outward * distance;
        float predicted = offset + slope * distance;
        if (!inImage(luma, row + tangent * predicted, wide + radius)) return false;

        float best = 0, shift = predicted;
        float2 near = tangent * min(wide, 0.9f);
        for (float dx = -radius; dx <= radius + 0.01f; dx += 0.5f) {
            float value = polarity * differential(luma, row + tangent * (predicted + dx), near);
            // Prefer the center of a plateau around the traced transition.
            float score = value - 0.015f * abs(dx) / radius;
            if (score > best) { best = score; shift = predicted + dx; }
        }
        float contrast = polarity * differential(luma, row + tangent * shift, tangent * wide);
        if (count >= 2 && peak >= 0.14f && contrast < 0.5f * peak) {
            float fraction = clamp((previousContrast - 0.5f * peak) / max(previousContrast - contrast, 1e-4f),
                                   0.0f, 1.0f);
            float edge = mix(previousD, distance, fraction);
            corner = seam + outward * edge + tangent * (offset + slope * edge);
            return true;
        }
        if (best < 0.10f || contrast < 0.14f) {
            if (count == 0 && distance <= 2.25f) continue;
            return false;
        }

        ++count;
        sumD += distance; sumX += shift; sumDD += distance * distance; sumDX += distance * shift;
        float determinant = count * sumDD - sumD * sumD;
        if (determinant > 0.1f) slope = (count * sumDX - sumD * sumX) / determinant;
        offset = (sumX - slope * sumD) / count;
        peak = max(peak, contrast);
        previousContrast = contrast;
        previousD = distance;
    }
    return false;
}

// Confirm that the refined quad still maps the two rows onto the registered codeword
// using polarity-agnostic local black/white reference levels derived from the strip.
// Rejects diagonal tracks that match at the seam but drift into adjacent cells, as
// well as glare-washed or low-separation patches.
bool validateStripRows(texture2d<half, access::sample> luma, thread const float2 corners[4],
                       StripMatch match, uint phase, device const uchar *code,
                       thread float &contrast) {
    float3x3 H;
    if (!quadHomography(corners, H)) return false;

    float darkSum = 0, lightSum = 0;
    uint refCount = 0;
    float diffs[32];
    bool clipped[32];
    float darks[32], lights[32];
    uint bits = min(match.bits, 32u);
    for (uint j = 0; j < bits; ++j) {
        float x = (float(j) + 0.5f) / float(match.bits);
        float2 top = warpQuad(H, float2(x, 0.25f));
        float2 bottom = warpQuad(H, float2(x, 0.75f));
        if (!inImage(luma, top) || !inImage(luma, bottom)) return false;
        float topVal = lumaAt(luma, top);
        float botVal = lumaAt(luma, bottom);
        float d = min(topVal, botVal);
        float l = max(topVal, botVal);
        darks[j] = d;
        lights[j] = l;
        clipped[j] = (d >= kGPSClippedHigh) || (l <= kGPSClippedLow);
        diffs[j] = botVal - topVal;
        if (!clipped[j] && (l - d) >= kGPSNoiseFloor) {
            darkSum += d;
            lightSum += l;
            ++refCount;
        }
    }
    if (refCount < kGPSMinRefNeighbors) return false;
    float refDark = darkSum / float(refCount);
    float refLight = lightSum / float(refCount);
    float refSep = refLight - refDark;
    if (refSep < kGPSMinLocalSep) return false;

    float minDiff = max(kGPSNoiseFloor, kGPSMinRelativeContrast * refSep);
    uint mismatches = 0;
    contrast = 0;
    for (uint j = 0; j < bits; ++j) {
        float expected = code[(phase + match.column + j) % 510] ? 1.0f : -1.0f;
        float observed = expected * diffs[j];
        bool straddles = (lights[j] >= refDark + 0.25f * refSep) && (darks[j] <= refLight - 0.25f * refSep);
        bool validBit = !clipped[j] && straddles && abs(diffs[j]) >= minDiff;
        if (!validBit || observed <= 0.0f) ++mismatches;
        contrast += max(0.0f, observed);
    }
    contrast /= float(bits);
    return mismatches <= kGPSMaxCodeErrors;
}

} // namespace
#endif
