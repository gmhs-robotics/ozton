#ifndef FieldGPSDecode_h
#define FieldGPSDecode_h
#include "FieldVision.h"

namespace {

// matchRuns stops once bitCount + columns > 32 and each run contributes >= 1 bit,
// so runs beyond 32 can never be consumed.
constant uint maxRuns = 32;
constant uint kPackedStripLimit = 4;
constant uint kPackedStripWords = 4;

float differential(texture2d<half, access::sample> luma, float2 p, float2 offset) {
    return lumaAt(luma, p + offset) - lumaAt(luma, p - offset);
}

// Extract consecutive valid Manchester run boundaries along `direction`.
// Consecutive valid runs share endpoints and strictly alternate polarity, so storing
// `crossings[0..count]` plus `firstDarkTop` is bit-exact with Run[count] at ~3.6x less stack.
uint extractRuns(texture2d<half, access::sample> luma, float2 start, float2 direction,
                 thread float *crossings, thread bool &firstDarkTop) {
    // Sample perpendicular to the strip direction so oblique walls and tilted handheld
    // angles measure true top-vs-bottom row contrast instead of vertical shear.
    float2 normal = float2(-direction.y, direction.x);
    float2 offset = normal * 2.0f;
    float2 maxCoord = float2(luma.get_width() - 1, luma.get_height() - 1) - 3.0f;
    float last = differential(luma, start, offset);
    float lastCrossing = 0.0f, peak = 0.0f;
    uint count = 0;
    bool crossed = false;
    for (uint step = 1; step <= 960 && count < maxRuns; ++step) {
        // Mathematically exact early exits:
        // 1. Once count >= 12, crossed is true and any future crossing is at >= step - 1.
        //    If (step - 1) - lastCrossing > 96, the next crossing is guaranteed to fail
        //    width <= 96 and break immediately with the exact same crossings[0..count].
        // 2. While count < 12, completing 12 - count more runs of width >= 1.4 requires
        //    a final crossing >= earliestStart + (12 - count) * 1.4; if > 960, impossible.
        if (count >= 12) {
            if (float(step - 1) - lastCrossing > 96.0f) break;
        } else {
            float earliestStart = crossed ? lastCrossing : float(step - 1);
            if (earliestStart + float(12 - count) * 1.4f > 960.0f) break;
        }
        float2 p = start + float(step) * direction;
        if (any(p < 3.0f) || any(p > maxCoord)) break;
        float contrast = differential(luma, p, offset);
        if ((contrast > 0.0f) != (last > 0.0f)) {
            float crossing = float(step - 1) - last / (contrast - last);
            float width = crossing - lastCrossing;
            if (crossed) {
                if (width >= 1.4f && width <= 96.0f && peak >= 0.14f) {
                    if (count == 0) {
                        crossings[0] = lastCrossing;
                        firstDarkTop = last > 0.0f;
                    }
                    crossings[++count] = crossing;
                } else if (count >= 12) {
                    break;
                } else {
                    count = 0;
                }
            }
            lastCrossing = crossing;
            crossed = true;
            peak = 0.0f;
        }
        peak = max(peak, abs(contrast));
        last = contrast;
    }
    return count;
}

struct StripMatch {
    uint strip, column, bits, errors, margin;
    float start, end, pitch;
};

bool matchRuns(thread const float *crossings, bool firstDarkTop, uint count,
               device const StripLandmark *strips, uint stripCount,
               device const uchar *code, threadgroup const uint *packedStrips,
               thread StripMatch &match, thread bool &sawAmbiguous) {
    // Manchester runs span one or two columns. Fit candidate initial pitches and track
    // the measured pitch locally so mild projective narrowing is not decoded as bits.
    float shortest = INFINITY;
    for (uint i = 0; i < min(count, 8u); ++i) shortest = min(shortest, crossings[i + 1] - crossings[i]);
    uint bestQuality = 0;
    uint seenBits[2] = {0, 0};
    uint seenPattern[2] = {0, 0};
    uint seenCount = 0;
    for (uint scaleIndex = 0; scaleIndex < 3; ++scaleIndex) {
        float initialScale = 0.9f + 0.11f * float(scaleIndex);
        float pitch = shortest * initialScale;
        uint bitCount = 0, pattern = 0, lastRun = 0;
        for (uint r = 0; r < count; ++r) {
            float width = crossings[r + 1] - crossings[r];
            uint columns = width / pitch < 1.48f ? 1 : 2;
            float observedPitch = width / float(columns);
            if (abs(observedPitch - pitch) > 0.34f * pitch || bitCount + columns > 32) break;
            pitch = mix(pitch, observedPitch, 0.25f);
            bool darkTop = firstDarkTop != bool(r & 1u);
            for (uint i = 0; i < columns; ++i) pattern |= uint(darkTop) << (bitCount++);
            lastRun = r;
        }
        if (bitCount < kGPSMinCodeBits) continue;
        // Identical (bitCount, pattern) across scales yields identical (best, next, quality),
        // so it can never improve bestQuality or change sawAmbiguous.
        bool duplicate = false;
        for (uint i = 0; i < seenCount; ++i) {
            if (seenBits[i] == bitCount && seenPattern[i] == pattern) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) continue;
        if (seenCount < 2) {
            seenBits[seenCount] = bitCount;
            seenPattern[seenCount] = pattern;
            ++seenCount;
        }

        uint mask = (bitCount == 32u) ? 0xFFFFFFFFu : ((1u << bitCount) - 1u);
        uint best = bitCount, next = bitCount, strip = 0, column = 0;
        for (uint s = 0; s < stripCount; ++s) {
            uint columns = strips[s].identity.z;
            if (s < kPackedStripLimit && columns <= 128u) {
                uint base = s * kPackedStripWords;
                for (uint c = 0; c + bitCount <= columns; ++c) {
                    uint word = c >> 5;
                    uint shift = c & 31u;
                    uint w0 = packedStrips[base + word];
                    uint candidate = shift == 0u
                        ? w0
                        : ((w0 >> shift) | ((word + 1u < kPackedStripWords ? packedStrips[base + word + 1u] : 0u) << (32u - shift)));
                    uint errors = popcount((candidate ^ pattern) & mask);
                    if (errors < best) { next = best; best = errors; strip = s; column = c; }
                    else next = min(next, errors);
                }
            } else {
                uint phase = strips[s].identity.y;
                uint candidate = 0;
                for (uint k = 0; k < bitCount - 1; ++k) candidate |= uint(code[(phase + k) % 510]) << k;
                candidate <<= 1;
                for (uint c = 0; c + bitCount <= columns; ++c) {
                    candidate = (candidate >> 1) | (uint(code[(phase + c + bitCount - 1) % 510]) << (bitCount - 1));
                    uint errors = popcount(candidate ^ pattern);
                    if (errors < best) { next = best; best = errors; strip = s; column = c; }
                    else next = min(next, errors);
                }
            }
        }
        if (best <= kGPSMaxCodeErrors && next < best + 3) {
            sawAmbiguous = true;
            continue;
        }
        if (best > kGPSMaxCodeErrors || next < best + 3) continue;
        uint quality = bitCount - 3 * best;
        if (quality <= bestQuality) continue;
        bestQuality = quality;
        match = {strip, column, bitCount, best, next - best,
                 crossings[0], crossings[lastRun + 1], pitch};
    }
    return bestQuality > 0;
}

} // namespace
#endif
