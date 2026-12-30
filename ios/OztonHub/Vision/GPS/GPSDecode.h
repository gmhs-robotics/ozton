#ifndef GPSDecode_h
#define GPSDecode_h
#include "GPSVision.h"

namespace {

// A match contains at most 32 bits and every run consumes at least one.
constant uint maxRuns = 32;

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
    uint count = 0, lastSignal = 0;
    bool crossed = false;
    for (uint step = 1; step <= 960 && count < maxRuns; ++step) {
        float2 p = start + float(step) * direction;
        if (!inImage(luma, p, 3)) break;
        float contrast = differential(luma, p, offset);
        // Stop following a seed once its row separation disappears. A strip
        // beyond a gap can still seed its own search from either direction.
        if (abs(contrast) >= kGPSNoiseFloor) lastSignal = step;
        if (step - lastSignal >= 12) break;
        if ((contrast > 0) != (last > 0)) {
            float crossing = float(step - 1) - last / (contrast - last);
            float width = crossing - lastCrossing;
            if (crossed) {
                if (width >= 1.4f && width <= 96.0f && peak >= 0.14f) {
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
               uint stripCount, device const uint *words, thread StripMatch &match,
               thread bool &sawAmbiguous) {
    // Manchester runs span one or two columns. Fit candidate initial pitches and track
    // the measured pitch locally so mild projective narrowing is not decoded as bits.
    float shortest = INFINITY;
    for (uint i = 0; i < min(count, 8u); ++i) shortest = min(shortest, runs[i].end - runs[i].begin);
    uint bestQuality = 0, previousBits = 0, previousPattern = 0;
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
        if (bitCount < kGPSMinCodeBits || (bitCount == previousBits && pattern == previousPattern)) continue;
        previousBits = bitCount;
        previousPattern = pattern;
        uint mask = 0xffffffffu >> (32 - bitCount);
        uint best = bitCount, next = bitCount, strip = 0, column = 0;
        for (uint s = 0; s < stripCount; ++s) {
            uint phase = strips[s].identity.y;
            uint columns = strips[s].identity.z;
            for (uint c = 0; c + bitCount <= columns; ++c) {
                uint errors = popcount((words[(phase + c) % 510] ^ pattern) & mask);
                if (errors < best) { next = best; best = errors; strip = s; column = c; }
                else next = min(next, errors);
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
                 runs[0].begin, runs[lastRun].end, pitch};
    }
    return bestQuality > 0;
}

} // namespace
#endif
