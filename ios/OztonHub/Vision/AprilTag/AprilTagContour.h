#ifndef AprilTagContour_h
#define AprilTagContour_h
#include "AprilTagVision.h"

namespace {

constant int2 contourNeighbors[8] = {
    {-1,0}, {-1,-1}, {0,-1}, {1,-1}, {1,0}, {1,1}, {0,1}, {-1,1}
};

struct Contour {
    int2 seed;
    float threshold;
    int maxRadius;
};

struct ContourTurns {
    short2 points[32];
    uint count;
};

// Moore tracing follows the exterior black-border component. Close on the original directed
// edge, since touching components can revisit the seed before finishing their boundary.
bool contourExtreme(texture2d<half, access::sample> image, Contour contour, uint mode,
                    float2 origin, float2 axis, thread float2 &lo, thread float2 &hi,
                    thread ContourTurns &turns) {
    int2 p = contour.seed;
    int2 first = p;
    int back = 2;
    float minimum = INFINITY, maximum = -INFINITY;
    // Squared distance and signed area reach their maxima at run endpoints.
    // Keep the seed first for ties. Noisy contours can exceed the cache and
    // still get the full unmodified trace for each subsequent extremum.
    if (turns.count > 0 && turns.count <= 32) {
        for (uint i = 0; i < turns.count; ++i) {
            float2 point = float2(turns.points[i]);
            float2 relative = point - origin;
            float score = mode == 0 ? dot(relative, relative) : cross2(axis, relative);
            if (score > maximum) { maximum = score; hi = point; }
            if (score < minimum) { minimum = score; lo = point; }
        }
        return true;
    }
    int previousDirection = -1;
    for (int step = 0; step < max(2048, contour.maxRadius * 8); ++step) {
        int found = -1;
        int2 next = p;
        for (int j = 1; j <= 8; ++j) {
            int k = (back + j) & 7;
            int2 q = p + contourNeighbors[k];
            if (!inImage(image, float2(q), 1.0f)) return false;
            if (lumaAt(image, float2(q)) < contour.threshold) {
                found = k;
                next = q;
                break;
            }
        }
        if (found < 0 || any(abs(next - contour.seed) > contour.maxRadius)) return false;
        if (step == 0) first = next;
        else if (all(p == contour.seed) && all(next == first)) return step >= 36;
        if (found != previousDirection && turns.count <= 32) {
            if (turns.count < 32) turns.points[turns.count] = short2(p);
            ++turns.count;
        }
        previousDirection = found;
        float2 relative = float2(p) - origin;
        float score = mode == 0 ? dot(relative, relative) : cross2(axis, relative);
        if (score > maximum) { maximum = score; hi = float2(p); }
        if (score < minimum) { minimum = score; lo = float2(p); }
        // The preceding neighbor lies in the same cardinal direction from
        // next for each adjacent cardinal/diagonal pair in contourNeighbors.
        back = ((found & ~1) + 6) & 7;
        p = next;
    }
    return false;
}

bool quadFromContour(texture2d<half, access::sample> image, Contour contour, thread float2 p[4]) {
    float2 ignored;
    ContourTurns turns;
    turns.count = 0;
    if (!contourExtreme(image, contour, 0, float2(contour.seed), 0, ignored, p[0], turns) ||
        !contourExtreme(image, contour, 0, p[0], 0, ignored, p[2], turns) ||
        !contourExtreme(image, contour, 1, p[0], p[2] - p[0], p[1], p[3], turns)) return false;
    for (uint j = 0; j < 4; ++j) {
        float2 side = p[(j + 1) & 3] - p[j];
        float2 next = p[(j + 2) & 3] - p[(j + 1) & 3];
        if (length_squared(side) < 100 || cross2(side, next) < 40) return false;
    }
    return true;
}

// Fit each border edge independently along the transition from the black border to the white
// quiet zone. Exclude corners from the fit so rounded blur does not pull the intersections in.
bool refineQuad(texture2d<half, access::sample> image, thread float2 p[4]) {
    float2 offsets[4], directions[4];
    for (uint j = 0; j < 4; ++j) {
        float2 edge = p[(j + 1) & 3] - p[j];
        float2 outward = normalize(float2(edge.y, -edge.x));
        float count = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 1; i < 12; ++i) {
            float t = float(i) / 12;
            float2 q = p[j] + t * edge;
            float weight = 0, moment = 0;
            // A blurred edge may pass the wide seed test but have no measurable
            // gradient over 1.5 pixels. Retry at twice the span within the border.
            for (int pass = 0; pass < 2 && weight == 0; ++pass) {
                float radius = pass == 0 ? 0.75f : 1.5f;
                for (int step = -4; step <= 6; ++step) {
                    float d = 0.5f * float(step);
                    if (!inImage(image, q + (d + radius) * outward)) continue;
                    float g = lumaAt(image, q + (d + radius) * outward)
                            - lumaAt(image, q + (d - radius) * outward);
                    // The first maximum biases a motion-blurred plateau inward.
                    if (g > 0.10f) { weight += g; moment += d * g; }
                }
            }
            if (weight == 0) continue;
            float offset = moment / weight;
            count += 1;
            sx += t; sy += offset; sxx += t * t; sxy += t * offset;
        }
        float denominator = count * sxx - sx * sx;
        if (count < 7 || denominator < 0.1f) return false;
        float slope = (count * sxy - sx * sy) / denominator;
        float intercept = (sy - slope * sx) / count;
        offsets[j] = p[j] + intercept * outward;
        directions[j] = edge + slope * outward;
    }
    for (uint j = 0; j < 4; ++j) {
        uint prev = (j + 3) & 3;
        float denom = cross2(directions[j], directions[prev]);
        if (abs(denom) < 40) return false;
        float t = cross2(offsets[prev] - offsets[j], directions[prev]) / denom;
        p[j] = offsets[j] + t * directions[j];
    }
    return true;
}

} // namespace
#endif
