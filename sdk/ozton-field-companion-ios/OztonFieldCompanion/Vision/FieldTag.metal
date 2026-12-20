#include "FieldTagContour.h"

namespace {

bool homography(thread const float2 p[4], thread float3x3 &H) {
    float2 a = p[1] - p[2], b = p[3] - p[2];
    float2 c = p[0] - p[1] + p[2] - p[3];
    float d = cross2(a, b);
    if (abs(d) < 40) return false;
    float g = cross2(c, b) / d, h = cross2(a, c) / d;
    H = float3x3(float3(p[1] * (1 + g) - p[0], g),
                 float3(p[3] * (1 + h) - p[0], h), float3(p[0], 1));
    return true;
}

float2 warp(float3x3 H, float2 p) {
    float3 q = H * float3(p, 1);
    return q.xy / q.z;
}

bool readTag(texture2d<half, access::sample> image, float3x3 H, device const uint2 *cells,
             device const TagLandmark *tags, uint count, thread uint &id,
             thread uint &rotation, thread uint &quality) {
    float darkSum = 0, lightSum = 0;
    float dark[32], light[32];
    for (uint i = 0; i < 8; ++i) {
        float t = (float(i) + 0.5f) / 8;
        float2 p[4] = {{t, 0}, {1, t}, {1-t, 1}, {0, 1-t}};
        float2 n[4] = {{0, 1}, {-1, 0}, {0, -1}, {1, 0}};
        for (uint j = 0; j < 4; ++j) {
            float2 outside = warp(H, p[j] - n[j] / 16);
            if (!inImage(image, outside, 1)) return false;
            uint k = 4 * i + j;
            dark[k] = lumaAt(image, warp(H, p[j] + n[j] / 16));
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

    uint best = 37, runnerUp = 37;
    for (uint r = 0; r < 4; ++r) {
        uint2 code = 0;
        for (uint i = 0; i < 36; ++i) {
            uint2 xy = cells[i];
            if (r == 1) xy = uint2(7 - xy.y, xy.x);
            if (r == 2) xy = 7 - xy;
            if (r == 3) xy = uint2(xy.y, 7 - xy.x);
            uint bit = lumaAt(image, warp(H, (float2(xy) + 0.5f) / 8)) > threshold;
            code.y = (code.y << 1) | (code.x >> 31);
            code.x = (code.x << 1) | bit;
        }
        for (uint j = 0; j < count; ++j) {
            uint2 x = code ^ tags[j].identity.yz;
            uint errors = popcount(x.x) + popcount(x.y);
            if (errors < best) { runnerUp = best; best = errors; id = j; rotation = r; }
            else runnerUp = min(runnerUp, errors);
        }
    }
    quality = uint(clamp(contrast, 0.0f, 1.0f) * 1000) + (2 - min(best, 2u)) * 1001;
    return best <= 2 && runnerUp >= best + 3;
}

} // namespace

kernel void fieldTags(texture2d<half, access::sample> luma [[texture(0)]],
                      constant FrameParameters &frame [[buffer(0)]],
                      device const TagLandmark *tags [[buffer(1)]],
                      device const uint2 *cells [[buffer(2)]],
                      device LandmarkObservation *candidates [[buffer(3)]],
                      uint2 tile [[thread_position_in_grid]],
                      uint2 grid [[threads_per_grid]]) {
    uint index = tile.y * grid.x + tile.x;
    candidates[index].identity = 0;
    float2 seed = float2(tile * uint2(12, 8) + uint2(6, 0));
    for (uint j = 0; j < 8; ++j, seed.y += 1) {
        if (!inImage(luma, seed, 4)) continue;
        float inside = lumaAt(luma, seed);
        float outside = lumaAt(luma, seed - float2(0, 1));
        if (outside - inside < 0.12f) continue;
        float threshold = 0.5f * (inside + outside);
        if (lumaAt(luma, seed + float2(0, 2)) > threshold) continue;
        Contour contour = {int2(seed), threshold, 280};
        float2 vertices[4];
        if (!quadFromContour(luma, contour, vertices)) continue;
        float3x3 H;
        uint tag = 0, rotation = 0, quality = 0;
        if (!homography(vertices, H) ||
            !readTag(luma, H, cells, tags, frame.counts.y + frame.counts.w, tag, rotation, quality) ||
            !refineQuad(luma, vertices) || !homography(vertices, H) ||
            !readTag(luma, H, cells, tags, frame.counts.y + frame.counts.w, tag, rotation, quality)) continue;
        LandmarkObservation match;
        for (uint k = 0; k < 4; ++k) {
            match.image[k] = vertices[(k + rotation) & 3];
            match.world[k] = tags[tag].world[k];
        }
        match.identity = uint4(tag < frame.counts.y ? 2 : 4, frame.counts.z + tag, tags[tag].identity.x, quality);
        candidates[index] = match;
        return;
    }
}
