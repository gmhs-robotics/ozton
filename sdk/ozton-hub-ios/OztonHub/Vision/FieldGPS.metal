#include "FieldGPSDecode.h"

namespace {

// Find the observed termination of a column transition along the strip normal.
// Contrast across a transition cancels uniform wall intensity and works at any roll angle.
bool refineCorner(texture2d<half, access::sample> luma, float2 seam, float2 tangent,
                  float pitch, float side, thread float2 &corner) {
    float2 normal = float2(-tangent.y, tangent.x);
    float2 horizontal = tangent * clamp(pitch * 0.25f, 0.9f, 2.5f);
    float start = 1.5f, limit = clamp(2.7f * pitch, 6.0f, 85.0f);
    float bestScore = 0, bestDistance = 0, bestShift = 0;
    for (int k = -2; k <= 2; ++k) {
        float shift = float(k) * 0.5f;
        float2 base = seam + tangent * shift;
        float reference = abs(differential(luma, base + normal * (side * start), horizontal));
        if (reference < 0.11f) continue;
        for (float d = 2.5f; d <= limit; d += 0.5f) {
            float2 inner = base + normal * (side * (d - 0.75f));
            float2 outer = base + normal * (side * (d + 0.75f));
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
    if (bestScore < 0.016f) return false;
    corner = seam + tangent * bestShift + normal * (side * bestDistance);
    return true;
}

bool stripObservation(texture2d<half, access::sample> luma, float2 start, float2 direction,
                      device const StripLandmark *strips, uint count, device const uchar *code,
                      thread LandmarkObservation &observation, thread bool &sawAmbiguous) {
    Run runs[maxRuns];
    uint runCount = extractRuns(luma, start, direction, runs);
    if (runCount < 12) return false;
    StripMatch match;
    if (!matchRuns(runs, runCount, strips, count, code, match, sawAmbiguous)) return false;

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
    observation.world[0] = float4(a.xyz, float(match.bits));
    observation.world[1] = b;
    observation.world[2] = b + 2 * strip.downward;
    observation.world[3] = a + 2 * strip.downward;
    observation.identity = uint4(1, match.strip, strip.identity.x,
                                 100 * (match.bits - 3 * match.errors) + match.margin);
    return true;
}

inline float2 rotate2(float2 v, float angle) {
    float c = cos(angle), s = sin(angle);
    return float2(v.x * c - v.y * s, v.x * s + v.y * c);
}

} // namespace

// Coarse GPU pass: screen 16x8 tiles independently for near-horizontal seams (|dy| >= |dx|,
// covering upright/tilted/upside-down) AND near-vertical seams (|dx| > |dy|, covering
// sideways phone under Orientation Lock) so orthogonal square boundaries never shadow a strip.
kernel void fieldGPSCoarse(texture2d<half, access::sample> luma [[texture(0)]],
                           device ActiveGPSTile *activeTiles [[buffer(0)]],
                           device GPSCounters &counters [[buffer(1)]],
                           uint2 tile [[thread_position_in_grid]]) {
    float2 base = float2(tile * uint2(16, 8));
    float bestHScore = 0, bestVScore = 0;
    float2 bestHOrigin = 0, bestHTangent = float2(1, 0);
    float2 bestVOrigin = 0, bestVTangent = float2(0, 1);

    // 1. Horizontal-ish seams (left edge x=0, y=0..7)
    for (uint y = 0; y < 8; ++y) {
        float2 p = base + float2(0.0f, float(y));
        if (!inImage(luma, p, 3)) continue;
        float2 d = float2(lumaAt(luma, p + float2(1, 0)) - lumaAt(luma, p - float2(1, 0)),
                          lumaAt(luma, p + float2(0, 1)) - lumaAt(luma, p - float2(0, 1)));
        float magY = abs(d.y);
        if (magY < 0.12f || abs(d.x) > magY) continue;
        float2 tangent = normalize(float2(1.0f, -d.x / d.y));
        float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
        float left = differential(luma, p, normal);
        uint flips = 0;
        for (uint step = 4; step <= 64; step += 4) {
            float2 q = p + float(step) * tangent;
            if (!inImage(luma, q, 3)) break;
            float right = differential(luma, q, normal);
            if (abs(right) < 0.12f) continue;
            flips += (left > 0) != (right > 0);
            left = right;
        }
        if (flips < 2) continue;
        float score = magY * float(flips);
        if (score > bestHScore) {
            bestHScore = score;
            bestHOrigin = p;
            bestHTangent = tangent;
        }
    }

    // 2. Vertical-ish seams (top edge y=0, x=0..15) for sideways phone orientations
    for (uint x = 0; x < 16; ++x) {
        float2 p = base + float2(float(x), 0.0f);
        if (!inImage(luma, p, 3)) continue;
        float2 d = float2(lumaAt(luma, p + float2(1, 0)) - lumaAt(luma, p - float2(1, 0)),
                          lumaAt(luma, p + float2(0, 1)) - lumaAt(luma, p - float2(0, 1)));
        float magX = abs(d.x);
        if (magX < 0.12f || abs(d.y) >= magX) continue;
        float2 tangent = normalize(float2(-d.y / d.x, 1.0f));
        float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
        float left = differential(luma, p, normal);
        uint flips = 0;
        for (uint step = 4; step <= 64; step += 4) {
            float2 q = p + float(step) * tangent;
            if (!inImage(luma, q, 3)) break;
            float right = differential(luma, q, normal);
            if (abs(right) < 0.12f) continue;
            flips += (left > 0) != (right > 0);
            left = right;
        }
        if (flips < 2) continue;
        float score = magX * float(flips);
        if (score > bestVScore) {
            bestVScore = score;
            bestVOrigin = p;
            bestVTangent = tangent;
        }
    }

    if (bestHScore > 0) {
        uint slot = atomic_fetch_add_explicit(&counters.activeTiles, 1u, memory_order_relaxed);
        if (slot < kMaxActiveGPSTiles) {
            activeTiles[slot] = {bestHOrigin, bestHTangent};
        }
    }
    if (bestVScore > 0) {
        uint slot = atomic_fetch_add_explicit(&counters.activeTiles, 1u, memory_order_relaxed);
        if (slot < kMaxActiveGPSTiles) {
            activeTiles[slot] = {bestVOrigin, bestVTangent};
        }
    }
}

// Fine GPU pass: decode Manchester runs along both +tangent and -tangent (full 360-deg
// roll invariance), match LFSR strip phase, and refine corners on active coarse tiles.
kernel void fieldGPSDecode(texture2d<half, access::sample> luma [[texture(0)]],
                           constant FrameParameters &frame [[buffer(0)]],
                           device const StripLandmark *strips [[buffer(1)]],
                           device const uchar *code [[buffer(2)]],
                           device const ActiveGPSTile *activeTiles [[buffer(3)]],
                           device GPSCounters &counters [[buffer(4)]],
                           device LandmarkObservation *observations [[buffer(5)]],
                           uint index [[thread_position_in_grid]]) {
    uint activeCount = min(atomic_load_explicit(&counters.activeTiles, memory_order_relaxed), kMaxActiveGPSTiles);
    if (index >= activeCount) return;

    ActiveGPSTile seed = activeTiles[index];
    LandmarkObservation best;
    best.identity = 0;
    bool sawAmbiguous = false;
    for (int sign = 0; sign < 2; ++sign) {
        float2 baseDir = sign == 0 ? seed.tangent : -seed.tangent;
        for (int i = -2; i <= 2; ++i) {
            float2 dir = i == 0 ? baseDir : rotate2(baseDir, 0.04f * float(i));
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, dir, strips, frame.counts.z, code, match, sawAmbiguous)
                && match.identity.w > best.identity.w) {
                best = match;
            }
        }
    }
    if (best.identity.x) {
        uint slot = atomic_fetch_add_explicit(&counters.observations, 1u, memory_order_relaxed);
        if (slot < kMaxGPSObservations) {
            observations[slot] = best;
        }
    } else if (sawAmbiguous) {
        atomic_fetch_add_explicit(&counters.ambiguous, 1u, memory_order_relaxed);
    }
}
