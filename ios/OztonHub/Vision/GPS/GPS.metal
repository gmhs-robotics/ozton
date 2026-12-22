#include "GPSCorners.h"

namespace {

bool stripObservation(texture2d<half, access::sample> luma, float2 start, float2 direction,
                      device const StripLandmark *strips, uint count, device const uchar *code,
                      thread LandmarkObservation &observation, thread bool &sawAmbiguous,
                      thread bool &decoded, thread uint &runCountOut, thread bool &fullExactOut) {
    Run runs[maxRuns];
    uint runCount = extractRuns(luma, start, direction, runs);
    runCountOut = runCount;
    if (runCount < 12) return false;
    StripMatch match;
    if (!matchRuns(runs, runCount, strips, count, code, match, sawAmbiguous)) return false;

    decoded = true;
    StripLandmark strip = strips[match.strip];
    uint phase = strip.identity.y;
    uint end = match.column + match.bits;
    float firstPolarity = code[(phase + match.column) % 510] ? -1 : 1;
    float lastPolarity = code[(phase + end - 1) % 510] ? 1 : -1;
    float2 first = start + match.start * direction;
    float2 last = start + match.end * direction;
    float leftPitch = length(last - first) / float(match.bits);
    if (!refineCorner(luma, first, direction, leftPitch, -1, firstPolarity, observation.image[0]) ||
        !refineCorner(luma, last, direction, match.pitch, -1, lastPolarity, observation.image[1]) ||
        !refineCorner(luma, last, direction, match.pitch, 1, -lastPolarity, observation.image[2]) ||
        !refineCorner(luma, first, direction, leftPitch, 1, -firstPolarity, observation.image[3])) return false;

    // Validate physical strip quad geometry before emitting an observation so sheared
    // floor/rail false positives are rejected at the source.
    float leftH = length(observation.image[3] - observation.image[0]);
    float rightH = length(observation.image[2] - observation.image[1]);
    float topW = length(observation.image[1] - observation.image[0]);
    float botW = length(observation.image[2] - observation.image[3]);
    float minH = min(leftH, rightH);
    if (minH < 4.0f || min(topW, botW) < 16.0f) return false;

    float area1 = cross2(observation.image[1] - observation.image[0],
                         observation.image[2] - observation.image[0]);
    float area2 = cross2(observation.image[2] - observation.image[0],
                         observation.image[3] - observation.image[0]);
    if (area1 <= 0.0f || area2 <= 0.0f) return false;

    float contrast;
    if (!validateStripRows(luma, observation.image, match, phase, code, contrast)) return false;

    float4 a = strip.origin + float(match.column) * strip.column;
    float4 b = a + float(match.bits) * strip.column;
    observation.world[0] = float4(a.xyz, float(match.column));
    observation.world[1] = float4(b.xyz, float(match.bits));
    observation.world[2] = b + 2 * strip.downward;
    observation.world[3] = a + 2 * strip.downward;
    observation.identity = uint4(1, match.strip, strip.identity.x,
                                 100 * (match.bits - 3 * match.errors) + uint(contrast * 64) + match.margin);
    // 30+ columns have minimum Hamming distance 6 across the stock strips, so a zero-error
    // match verified across both rows uniquely establishes this tile's direction and identity.
    if (match.bits >= 30 && match.errors == 0 && match.margin >= 3) {
        fullExactOut = true;
    }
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
kernel void gpsCoarse(texture2d<half, access::sample> luma [[texture(0)]],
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
        if (magY < kGPSMinCodeContrast || abs(d.x) > magY) continue;
        float2 tangent = normalize(float2(1.0f, -d.x / d.y));
        float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
        float left = differential(luma, p, normal);
        uint flips = 0;
        for (uint step = 4; step <= 64; step += 4) {
            float2 q = p + float(step) * tangent;
            if (!inImage(luma, q, 3)) break;
            float right = differential(luma, q, normal);
            if (abs(right) < kGPSMinCodeContrast) continue;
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
        if (magX < kGPSMinCodeContrast || abs(d.y) >= magX) continue;
        float2 tangent = normalize(float2(-d.y / d.x, 1.0f));
        float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
        float left = differential(luma, p, normal);
        uint flips = 0;
        for (uint step = 4; step <= 64; step += 4) {
            float2 q = p + float(step) * tangent;
            if (!inImage(luma, q, 3)) break;
            float right = differential(luma, q, normal);
            if (abs(right) < kGPSMinCodeContrast) continue;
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
// roll invariance) with coarse-to-fine angle search and lossless early exit on a full
// zero-error match.
kernel void gpsDecode(texture2d<half, access::sample> luma [[texture(0)]],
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
    bool decoded = false;
    bool fullExact = false;

    for (int sign = 0; sign < 2 && !fullExact; ++sign) {
        float2 baseDir = sign == 0 ? seed.tangent : -seed.tangent;
        // Probe coarse angles spanning [-0.08, 0.08] rad first. Only refine the
        // finer ±0.01 / ±0.02 rad neighbors around directions that produced real runs.
        bool hit0 = false, hitN4 = false, hitP4 = false;
        const float coarseAngles[5] = {0.0f, -0.04f, 0.04f, -0.08f, 0.08f};
        for (uint i = 0; i < 5 && !fullExact; ++i) {
            uint runCount = 0;
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, rotate2(baseDir, coarseAngles[i]),
                                 strips, frame.counts.z, code, match, sawAmbiguous, decoded,
                                 runCount, fullExact)
                && match.identity.w > best.identity.w) {
                best = match;
            }
            if (runCount >= 4) {
                if (i == 0) hit0 = true;
                else if (i == 1) hitN4 = true;
                else if (i == 2) hitP4 = true;
            }
        }
        if (fullExact) break;

        if (hit0 || hitN4) {
            uint runCount = 0;
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, rotate2(baseDir, -0.02f),
                                 strips, frame.counts.z, code, match, sawAmbiguous, decoded,
                                 runCount, fullExact)
                && match.identity.w > best.identity.w) {
                best = match;
            }
        }
        if (!fullExact && (hit0 || hitP4)) {
            uint runCount = 0;
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, rotate2(baseDir, 0.02f),
                                 strips, frame.counts.z, code, match, sawAmbiguous, decoded,
                                 runCount, fullExact)
                && match.identity.w > best.identity.w) {
                best = match;
            }
        }
        if (!fullExact && hit0) {
            uint runCount = 0;
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, rotate2(baseDir, -0.01f),
                                 strips, frame.counts.z, code, match, sawAmbiguous, decoded,
                                 runCount, fullExact)
                && match.identity.w > best.identity.w) {
                best = match;
            }
        }
        if (!fullExact && hit0) {
            uint runCount = 0;
            LandmarkObservation match;
            if (stripObservation(luma, seed.origin, rotate2(baseDir, 0.01f),
                                 strips, frame.counts.z, code, match, sawAmbiguous, decoded,
                                 runCount, fullExact)
                && match.identity.w > best.identity.w) {
                best = match;
            }
        }
    }
    if (decoded) atomic_fetch_add_explicit(&counters.decoded, 1u, memory_order_relaxed);
    if (best.identity.x) {
        uint slot = atomic_fetch_add_explicit(&counters.observations, 1u, memory_order_relaxed);
        if (slot < kMaxGPSObservations) {
            observations[slot] = best;
        }
    } else if (sawAmbiguous) {
        atomic_fetch_add_explicit(&counters.ambiguous, 1u, memory_order_relaxed);
    }
}
