#include "FieldGPSDecode.h"

namespace {

// Find the observed termination of a column transition. Contrast across a transition
// cancels uniform wall intensity and avoids substituting a nominal strip height.
bool refineCorner(texture2d<half, access::sample> luma, float2 seam, float2 tangent,
                  float pitch, float side, thread float2 &corner) {
    float2 horizontal = tangent * clamp(pitch * 0.25f, 0.9f, 2.5f);
    float start = 1.5f, limit = clamp(2.7f * pitch, 6.0f, 80.0f);
    float bestScore = 0, bestDistance = 0, bestShift = 0;
    for (int k = -2; k <= 2; ++k) {
        float shift = float(k) * 0.5f;
        float2 base = seam + tangent * shift;
        float reference = abs(differential(luma, base + float2(0, side * start), horizontal));
        if (reference < 0.12f) continue;
        for (float d = 2.5f; d <= limit; d += 0.5f) {
            float2 inner = base + float2(0, side * (d - 0.75f));
            float2 outer = base + float2(0, side * (d + 0.75f));
            if (!inImage(luma, outer, length(horizontal))) break;
            float a = abs(differential(luma, inner, horizontal));
            float b = abs(differential(luma, outer, horizontal));
            float response = (a - b) * min(a, reference);
            if (a >= 0.65f * reference && response > bestScore) {
                bestScore = response;
                bestDistance = d;
                bestShift = shift;
            }
        }
    }
    if (bestScore < 0.018f) return false;
    corner = seam + tangent * bestShift + float2(0, side * bestDistance);
    return true;
}

bool stripObservation(texture2d<half, access::sample> luma, float2 start, float2 direction,
                      device const StripLandmark *strips, uint count, device const uchar *code,
                      thread LandmarkObservation &observation) {
    Run runs[maxRuns];
    uint runCount = extractRuns(luma, start, direction, runs);
    if (runCount < 16) return false;
    StripMatch match;
    if (!matchRuns(runs, runCount, strips, count, code, match)) return false;

    float2 first = start + match.start * direction;
    float2 last = start + match.end * direction;
    float leftPitch = length(last - first) / float(match.bits);
    if (!refineCorner(luma, first, direction, leftPitch, -1, observation.image[0]) ||
        !refineCorner(luma, last, direction, match.pitch, -1, observation.image[1]) ||
        !refineCorner(luma, last, direction, match.pitch, 1, observation.image[2]) ||
        !refineCorner(luma, first, direction, leftPitch, 1, observation.image[3])) return false;

    StripLandmark strip = strips[match.strip];
    float4 a = strip.origin + float(match.column) * strip.column;
    float4 b = a + float(match.bits) * strip.column;
    observation.world[0] = a;
    observation.world[1] = b;
    observation.world[2] = b + 2 * strip.downward;
    observation.world[3] = a + 2 * strip.downward;
    observation.identity = uint4(1, match.strip, strip.identity.x,
                                 100 * (match.bits - 3 * match.errors) + match.margin);
    return true;
}

} // namespace

kernel void fieldGPS(texture2d<half, access::sample> luma [[texture(0)]],
                     constant FrameParameters &frame [[buffer(0)]],
                     device const StripLandmark *strips [[buffer(1)]],
                     device const uchar *code [[buffer(2)]],
                     device LandmarkObservation *candidates [[buffer(3)]],
                     uint2 tile [[thread_position_in_grid]],
                     uint2 grid [[threads_per_grid]]) {
    uint index = tile.y * grid.x + tile.x;
    candidates[index].identity = 0;
    float2 base = float2(tile * uint2(12, 6));
    LandmarkObservation best;
    best.identity = 0;
    for (uint y = 0; y < 6; ++y) {
        float2 p = base + float2(0, y);
        if (!inImage(luma, p, 3)) continue;
        float2 d = float2(lumaAt(luma, p + float2(1, 0)) - lumaAt(luma, p - float2(1, 0)),
                          lumaAt(luma, p + float2(0, 1)) - lumaAt(luma, p - float2(0, 1)));
        if (abs(d.y) < 0.15f || abs(d.x) > abs(d.y)) continue;
        float slope = -d.x / d.y;
        for (int i = -2; i <= 2; ++i) {
            float dy = slope + 0.06f * float(i);
            // Screen long content edges before tracing Manchester runs.
            float left = differential(luma, p, float2(0, 2));
            uint flips = 0;
            for (uint x = 4; x <= 24; x += 4) {
                float2 q = p + float(x) * float2(1, dy);
                if (!inImage(luma, q, 3)) break;
                float right = differential(luma, q, float2(0, 2));
                if (abs(right) < 0.14f) continue;
                flips += (left > 0) != (right > 0);
                left = right;
            }
            if (flips < 2) continue;
            LandmarkObservation match;
            if (stripObservation(luma, p, normalize(float2(1, dy)), strips, frame.counts.z, code, match)
                && match.identity.w > best.identity.w) best = match;
        }
    }
    if (best.identity.x) candidates[index] = best;
}
