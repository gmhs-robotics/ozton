#include "AprilTagContour.h"

namespace {

bool readTag(texture2d<half, access::sample> image, float3x3 H, device const uint2 *cells,
             device const TagLandmark *tags, uint count, thread uint &id,
             thread uint &rotation, thread uint &quality) {
    float darkSum = 0, lightSum = 0;
    float dark[32], light[32];
    for (uint i = 0; i < 8; ++i) {
        float t = (float(i) + 0.5f) / 8;
        float2 p[4] = {{t, 0}, {1, t}, {1 - t, 1}, {0, 1 - t}};
        float2 n[4] = {{0, 1}, {-1, 0}, {0, -1}, {1, 0}};
        for (uint j = 0; j < 4; ++j) {
            float2 outside = warpQuad(H, p[j] - n[j] / 16);
            if (!inImage(image, outside, 1)) return false;
            uint k = 4 * i + j;
            dark[k] = lumaAt(image, warpQuad(H, p[j] + n[j] / 16));
            light[k] = lumaAt(image, outside);
            darkSum += dark[k];
            lightSum += light[k];
        }
    }
    float contrast = (lightSum - darkSum) / 32;
    if (contrast < 0.20f) return false;
    float threshold = (lightSum + darkSum) / 64;
    uint black = 0, white = 0;
    for (uint i = 0; i < 32; ++i) {
        black += dark[i] < threshold;
        white += light[i] > threshold;
    }
    if (black < 30 || white < 28) return false;

    // The tag36h11 cell order advances by nine bits per clockwise quarter turn.
    uint2 code = 0;
    for (uint i = 0; i < 36; ++i) {
        uint bit = lumaAt(image, warpQuad(H, (float2(cells[i]) + 0.5f) / 8)) > threshold;
        code.y = (code.y << 1) | (code.x >> 31);
        code.x = (code.x << 1) | bit;
    }
    uint best = 37, runnerUp = 37;
    for (uint r = 0; r < 4; ++r) {
        for (uint j = 0; j < count; ++j) {
            uint2 x = code ^ tags[j].identity.yz;
            uint errors = popcount(x.x) + popcount(x.y);
            if (errors < best) { runnerUp = best; best = errors; id = j; rotation = r; }
            else runnerUp = min(runnerUp, errors);
        }
        code = uint2((code.x << 9) | (code.y << 5) | (code.x >> 27), (code.x >> 23) & 15u);
    }
    quality = uint(clamp(contrast, 0.0f, 1.0f) * 1000) + (2 - min(best, 2u)) * 1001;
    return best <= 2 && runnerUp >= best + 3;
}

} // namespace

// Group sparse edges together so long contours don't stall SIMD groups of
// empty tiles. A row mask preserves the original top-to-bottom search order.
kernel void aprilTagSeeds(texture2d<half, access::sample> luma [[texture(0)]],
                          device ushort4 *tiles [[buffer(0)]],
                          device atomic_uint &tileCount [[buffer(1)]],
                          uint2 tile [[thread_position_in_grid]]) {
    uint2 start = tile * uint2(12, 8) + uint2(6, 0);
    if (start.x + 4 >= luma.get_width()) return;
    uint mask = 0;
    float inside = lumaAt(luma, float2(start) - float2(0, 1));
    for (uint j = 0; j < 8 && start.y + j + 4 < luma.get_height(); ++j) {
        float outside = inside;
        inside = lumaAt(luma, float2(start + uint2(0, j)));
        if (start.y + j >= 4 && outside - inside >= 0.04f) mask |= 1u << j;
    }
    if (mask) {
        uint slot = atomic_fetch_add_explicit(&tileCount, 1u, memory_order_relaxed);
        tiles[slot] = ushort4(ushort2(start), ushort(mask), 0);
    }
}

kernel void aprilTagDetect(texture2d<half, access::sample> luma [[texture(0)]],
                           constant uint &tagCount [[buffer(0)]],
                           device const TagLandmark *tags [[buffer(1)]],
                           device const uint2 *cells [[buffer(2)]],
                           device LandmarkObservation *candidates [[buffer(3)]],
                           device atomic_uint &counter [[buffer(4)]],
                           device const ushort4 *tiles [[buffer(5)]],
                           device const atomic_uint &tileCount [[buffer(6)]],
                           uint tileIndex [[thread_position_in_grid]]) {
    if (tileIndex >= atomic_load_explicit(&tileCount, memory_order_relaxed)) return;
    ushort4 tile = tiles[tileIndex];
    // Preserve the 1080p angular search extent at higher capture resolutions.
    int longEdge = int(max(luma.get_width(), luma.get_height()));
    int contourRadius = max(280, 280 * longEdge / 1920);
    for (uint mask = tile.z; mask; mask &= mask - 1) {
        float2 seed = float2(tile.xy) + float2(0, ctz(mask));
        float inside = lumaAt(luma, seed);
        float outside = lumaAt(luma, seed - float2(0, 1));
        float threshold = 0.5f * (inside + outside);
        if (outside - inside < 0.12f) {
            // Motion spreads a border across several rows. Trace only the crossing
            // of the wider transition, never every pixel along the ramp.
            if (!inImage(luma, seed, 6)) continue;
            float light = lumaAt(luma, seed - float2(0, 6));
            float dark = lumaAt(luma, seed + float2(0, 5));
            threshold = 0.5f * (light + dark);
            if (light - dark < 0.30f || inside >= threshold || outside < threshold) continue;
        }
        if (lumaAt(luma, seed + float2(0, 2)) > threshold) continue;
        Contour contour = {int2(seed), threshold, contourRadius};
        float2 vertices[4];
        if (!quadFromContour(luma, contour, vertices)) continue;
        float3x3 H;
        uint tag = 0, rotation = 0, quality = 0;
        if (!quadHomography(vertices, H) ||
            !readTag(luma, H, cells, tags, tagCount, tag, rotation, quality) ||
            !refineQuad(luma, vertices) || !quadHomography(vertices, H)) continue;
        uint refinedTag = 0, refinedRotation = 0;
        if (!readTag(luma, H, cells, tags, tagCount, refinedTag, refinedRotation, quality) ||
            refinedTag != tag || refinedRotation != rotation) continue;
        LandmarkObservation match;
        for (uint k = 0; k < 4; ++k) {
            match.image[k] = vertices[(k + rotation) & 3];
            match.world[k] = 0;
        }
        match.identity = uint4(4, tag, tags[tag].identity.x, quality);
        // Each tile emits at most once, so the full grid allocation also covers duplicates.
        uint index = atomic_fetch_add_explicit(&counter, 1u, memory_order_relaxed);
        candidates[index] = match;
        return;
    }
}
