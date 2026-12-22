#include "FieldGPSCorners.h"

namespace {

void tryStripObservation(texture2d<half, access::sample> luma, float2 start, float2 direction,
                         device const StripLandmark *strips, uint count, device const uchar *code,
                         threadgroup const uint *packedStrips,
                         thread LandmarkObservation &best, thread bool &sawAmbiguous, thread bool &decoded) {
    float crossings[maxRuns + 1];
    bool firstDarkTop = false;
    uint runCount = extractRuns(luma, start, direction, crossings, firstDarkTop);
    if (runCount < 12) return;
    StripMatch match;
    if (!matchRuns(crossings, firstDarkTop, runCount, strips, count, code, packedStrips, match, sawAmbiguous)) return;

    decoded = true;
    StripLandmark strip = strips[match.strip];
    uint phase = strip.identity.y;
    uint end = match.column + match.bits;
    float firstPolarity = code[(phase + match.column) % 510] ? -1 : 1;
    float lastPolarity = code[(phase + end - 1) % 510] ? 1 : -1;
    float2 first = start + match.start * direction;
    float2 last = start + match.end * direction;
    float leftPitch = length(last - first) / float(match.bits);
    float2 corners[4];
    if (!refineCorner(luma, first, direction, leftPitch, -1, firstPolarity, corners[0]) ||
        !refineCorner(luma, last, direction, match.pitch, -1, lastPolarity, corners[1]) ||
        !refineCorner(luma, last, direction, match.pitch, 1, -lastPolarity, corners[2]) ||
        !refineCorner(luma, first, direction, leftPitch, 1, -firstPolarity, corners[3])) return;

    // Validate physical strip quad geometry before emitting an observation so sheared
    // floor/rail false positives are rejected at the source.
    float leftH = length(corners[3] - corners[0]);
    float rightH = length(corners[2] - corners[1]);
    float topW = length(corners[1] - corners[0]);
    float botW = length(corners[2] - corners[3]);
    float minH = min(leftH, rightH);
    if (minH < 4.0f || min(topW, botW) < 16.0f) return;

    float area1 = cross2(corners[1] - corners[0], corners[2] - corners[0]);
    float area2 = cross2(corners[2] - corners[0], corners[3] - corners[0]);
    if (area1 <= 0.0f || area2 <= 0.0f) return;

    float contrast;
    if (!validateStripRows(luma, corners, match, phase, code, contrast)) return;

    uint quality = 100 * (match.bits - 3 * match.errors) + uint(contrast * 64) + match.margin;
    if (quality <= best.identity.w) return;

    float4 a = strip.origin + float(match.column) * strip.column;
    float4 b = a + float(match.bits) * strip.column;
    for (uint i = 0; i < 4; ++i) best.image[i] = corners[i];
    best.world[0] = float4(a.xyz, float(match.column));
    best.world[1] = float4(b.xyz, float(match.bits));
    best.world[2] = b + 2 * strip.downward;
    best.world[3] = a + 2 * strip.downward;
    best.identity = uint4(1, match.strip, strip.identity.x, quality);
}

inline float2 rotateCS(float2 v, float c, float s) {
    return float2(v.x * c - v.y * s, v.x * s + v.y * c);
}

// Precomputed (cos, sin) for {0, +-0.01, +-0.02, +-0.04, +-0.08} rad.
constant float2 kSearchAngleCS[9] = {
    float2(1.0f, 0.0f),
    float2(0.99995000f, -0.00999983f),
    float2(0.99995000f,  0.00999983f),
    float2(0.99980001f, -0.01999867f),
    float2(0.99980001f,  0.01999867f),
    float2(0.99920011f, -0.03998933f),
    float2(0.99920011f,  0.03998933f),
    float2(0.99680171f, -0.07991469f),
    float2(0.99680171f,  0.07991469f),
};

} // namespace

// Coarse GPU pass: screen 16x8 tiles independently for near-horizontal seams (|dy| >= |dx|,
// covering upright/tilted/upside-down) AND near-vertical seams (|dx| > |dy|, covering
// sideways phone under Orientation Lock) so orthogonal square boundaries never shadow a strip.
kernel void fieldGPSCoarse(texture2d<half, access::sample> luma [[texture(0)]],
                           device ActiveGPSTile *activeTiles [[buffer(0)]],
                           device GPSCounters &counters [[buffer(1)]],
                           uint2 tile [[thread_position_in_grid]]) {
    float2 base = float2(tile * uint2(16, 8));
    float2 maxCoord = float2(luma.get_width() - 1, luma.get_height() - 1) - 3.0f;
    float bestHScore = 0, bestVScore = 0;
    float2 bestHOrigin = 0, bestHTangent = float2(1, 0);
    float2 bestVOrigin = 0, bestVTangent = float2(0, 1);

    // 1. Horizontal-ish seams (left edge x=0, y=0..7): preload the 10-pixel column once
    // and only fetch the orthogonal +/-x samples when |dy| passes the edge threshold.
    float baseSample = 0.0f;
    bool hasBaseSample = false;
    if (base.x >= 3.0f && base.x <= maxCoord.x && base.y <= maxCoord.y && base.y + 7.0f >= 3.0f) {
        float col[10];
        for (int y = -1; y <= 8; ++y) {
            col[y + 1] = lumaAt(luma, base + float2(0.0f, float(y)));
        }
        baseSample = col[1];
        hasBaseSample = true;
        for (uint y = 0; y < 8; ++y) {
            float2 p = base + float2(0.0f, float(y));
            if (p.y < 3.0f || p.y > maxCoord.y) continue;
            float dy = col[y + 2] - col[y];
            float magY = abs(dy);
            if (magY < 0.12f) continue;
            float dx = lumaAt(luma, p + float2(1, 0)) - lumaAt(luma, p - float2(1, 0));
            if (abs(dx) > magY) continue;
            float2 tangent = normalize(float2(1.0f, -dx / dy));
            float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
            float left = differential(luma, p, normal);
            uint flips = 0;
            for (uint step = 4; step <= 64; step += 4) {
                float2 q = p + float(step) * tangent;
                if (any(q < 3.0f) || any(q > maxCoord)) break;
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
    }

    // 2. Vertical-ish seams (top edge y=0, x=0..15) for sideways phone orientations:
    // preload the 18-pixel row once and only fetch +/-y when |dx| passes the threshold.
    if (base.y >= 3.0f && base.y <= maxCoord.y && base.x <= maxCoord.x && base.x + 15.0f >= 3.0f) {
        float row[18];
        for (int x = -1; x <= 16; ++x) {
            row[x + 1] = (x == 0 && hasBaseSample) ? baseSample : lumaAt(luma, base + float2(float(x), 0.0f));
        }
        for (uint x = 0; x < 16; ++x) {
            float2 p = base + float2(float(x), 0.0f);
            if (p.x < 3.0f || p.x > maxCoord.x) continue;
            float dx = row[x + 2] - row[x];
            float magX = abs(dx);
            if (magX < 0.12f) continue;
            float dy = lumaAt(luma, p + float2(0, 1)) - lumaAt(luma, p - float2(0, 1));
            if (abs(dy) >= magX) continue;
            float2 tangent = normalize(float2(-dy / dx, 1.0f));
            float2 normal = float2(-tangent.y, tangent.x) * 2.0f;
            float left = differential(luma, p, normal);
            uint flips = 0;
            for (uint step = 4; step <= 64; step += 4) {
                float2 q = p + float(step) * tangent;
                if (any(q < 3.0f) || any(q > maxCoord)) break;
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
                           uint index [[thread_position_in_grid]],
                           uint lid [[thread_index_in_threadgroup]],
                           uint tgSize [[threads_per_threadgroup]],
                           uint tgId [[threadgroup_position_in_grid]]) {
    uint activeCount = min(atomic_load_explicit(&counters.activeTiles, memory_order_relaxed), kMaxActiveGPSTiles);
    // Uniform threadgroup early-exit so inactive threadgroups skip SRAM packing and barrier.
    if (tgId * tgSize >= activeCount) return;

    threadgroup uint packedStrips[kPackedStripLimit * kPackedStripWords];
    uint packedCount = min(frame.counts.z, kPackedStripLimit);
    uint totalWords = packedCount * kPackedStripWords;
    for (uint slot = lid; slot < totalWords; slot += tgSize) {
        uint s = slot >> 2;
        uint w = slot & 3u;
        uint phase = strips[s].identity.y;
        uint columns = strips[s].identity.z;
        uint baseCol = w << 5;
        uint limit = baseCol < columns ? min(32u, columns - baseCol) : 0u;
        uint word = 0u;
        for (uint b = 0; b < limit; ++b) {
            word |= uint(code[(phase + baseCol + b) % 510] != 0) << b;
        }
        packedStrips[slot] = word;
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);

    if (index >= activeCount) return;

    ActiveGPSTile seed = activeTiles[index];
    LandmarkObservation best;
    best.identity = 0;
    bool sawAmbiguous = false;
    bool decoded = false;
    for (int sign = 0; sign < 2; ++sign) {
        float2 baseDir = sign == 0 ? seed.tangent : -seed.tangent;
        // Search seam direction at both fine and coarse offsets. Wide projected
        // strips lose their two-row contrast sooner for the same angular error.
        for (uint a = 0; a < 9; ++a) {
            float2 cs = kSearchAngleCS[a];
            float2 dir = rotateCS(baseDir, cs.x, cs.y);
            tryStripObservation(luma, seed.origin, dir, strips, frame.counts.z, code,
                                packedStrips, best, sawAmbiguous, decoded);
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
