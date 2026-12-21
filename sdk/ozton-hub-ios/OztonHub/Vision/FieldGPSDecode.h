#ifndef FieldGPSDecode_h
#define FieldGPSDecode_h
#include "FieldVision.h"

namespace {

constant uint maxRuns = 64;
constant uint minBits = 16;

float differential(texture2d<half, access::sample> luma, float2 p, float2 offset) {
    return lumaAt(luma, p + offset) - lumaAt(luma, p - offset);
}

struct Run {
    float begin, end;
    bool darkTop;
};

uint extractRuns(texture2d<half, access::sample> luma, float2 start, float2 direction,
                 thread Run *runs) {
    // Sample perpendicular to the strip direction so oblique walls and tilted handheld
    // angles measure true top-vs-bottom row contrast instead of vertical shear.
    float2 normal = float2(-direction.y, direction.x);
    float2 offset = normal * 2.0f;
    float last = differential(luma, start, offset);
    float lastCrossing = 0, peak = 0;
    uint count = 0;
    bool crossed = false;
    for (uint step = 1; step <= 1280 && count < maxRuns; ++step) {
        float2 p = start + float(step) * direction;
        if (!inImage(luma, p, 3)) break;
        float contrast = differential(luma, p, offset);
        if ((contrast > 0) != (last > 0)) {
            float crossing = float(step - 1) - last / (contrast - last);
            float width = crossing - lastCrossing;
            if (crossed) {
                if (width >= 1.3f && width <= 110.0f && peak >= 0.12f) {
                    runs[count++] = {lastCrossing, crossing, last > 0};
                } else if (count >= 12) {
                    break;
                } else {
                    count = 0;
                }
            }
            lastCrossing = crossing;
            crossed = true;
            peak = 0;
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

bool matchRuns(thread const Run *runs, uint count, device const StripLandmark *strips,
               uint stripCount, device const uchar *code, thread StripMatch &match,
               thread bool &sawAmbiguous) {
    // Manchester runs span one or two columns. Fit candidate initial pitches and track
    // the measured pitch locally so projective foreshortening is not misread as bits.
    float shortest = INFINITY;
    for (uint i = 0; i < min(count, 8u); ++i) shortest = min(shortest, runs[i].end - runs[i].begin);
    uint bestQuality = 0;
    for (uint scaleIndex = 0; scaleIndex < 3; ++scaleIndex) {
        float initialScale = 0.9f + 0.11f * float(scaleIndex);
        float pitch = shortest * initialScale;
        uint bitCount = 0, pattern = 0, lastRun = 0;
        for (uint r = 0; r < count; ++r) {
            float width = runs[r].end - runs[r].begin;
            uint columns = width / pitch < 1.48f ? 1 : 2;
            float observedPitch = width / float(columns);
            if (abs(observedPitch - pitch) > 0.34f * pitch || bitCount + columns > 32) break;
            pitch = mix(pitch, observedPitch, 0.25f);
            for (uint i = 0; i < columns; ++i) pattern |= uint(runs[r].darkTop) << (bitCount++);
            lastRun = r;
        }
        if (bitCount < minBits) continue;
        uint best = bitCount, next = bitCount, strip = 0, column = 0;
        for (uint s = 0; s < stripCount; ++s) {
            uint phase = strips[s].identity.y;
            uint columns = strips[s].identity.z;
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
        uint maxErrors = bitCount < 22 ? 1u : 2u;
        if (best <= maxErrors && next < best + 3) {
            sawAmbiguous = true;
            continue;
        }
        if (best > maxErrors || next < best + 3) continue;

        // Extend the uniquely locked segment along any remaining runs on the same strip
        // so single-wall views get the widest physical lever arm for pose estimation.
        uint phase = strips[strip].identity.y;
        uint stripCols = strips[strip].identity.z;
        uint totalBits = bitCount;
        uint totalErrors = best;
        uint extendedLastRun = lastRun;
        float extPitch = pitch;
        for (uint r = lastRun + 1; r < count; ++r) {
            float width = runs[r].end - runs[r].begin;
            uint cols = width / extPitch < 1.48f ? 1 : 2;
            float obsPitch = width / float(cols);
            if (abs(obsPitch - extPitch) > 0.36f * extPitch || column + totalBits + cols > stripCols) break;
            uint runErrors = 0;
            for (uint i = 0; i < cols; ++i) {
                uchar expected = code[(phase + column + totalBits + i) % 510];
                runErrors += uint(runs[r].darkTop) != uint(expected);
            }
            if (runErrors > 0 && (totalErrors + runErrors) * 12 > (totalBits + cols)) break;
            extPitch = mix(extPitch, obsPitch, 0.25f);
            totalBits += cols;
            totalErrors += runErrors;
            extendedLastRun = r;
        }

        uint quality = totalBits - 3 * totalErrors;
        if (quality <= bestQuality) continue;
        bestQuality = quality;
        match = {strip, column, totalBits, totalErrors, next - best,
                 runs[0].begin, runs[extendedLastRun].end, extPitch};
    }
    return bestQuality > 0;
}

} // namespace
#endif
