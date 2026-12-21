#include "FieldVision.h"

kernel void fieldSelect(device const LandmarkObservation *gps [[buffer(0)]],
                        device const LandmarkObservation *tags [[buffer(1)]],
                        device const GPSCounters &counters [[buffer(2)]],
                        constant uint4 &counts [[buffer(3)]], // reserved, tagGridCount, gpsStripCount, detectRobotTags
                        device LandmarkObservation *selected [[buffer(4)]],
                        uint landmark [[thread_position_in_grid]]) {
    selected[landmark].identity = 0;
    bool isStrip = landmark < counts.z;
    if (!isStrip && counts.w == 0) return;

    device const LandmarkObservation *candidates = isStrip ? gps : tags;
    uint size = isStrip
        ? min(atomic_load_explicit(&counters.observations, memory_order_relaxed), kMaxGPSObservations)
        : counts.y;

    // For GPS strips, all real wall strips in a frame share the camera's projected gravity
    // ("down") direction. Compute the quality-weighted dominant down vector so 180-deg
    // reversed-scan ghost matches on real strips are rejected cleanly at any 360-deg roll.
    float2 dominantDown = float2(0.0f);
    if (isStrip) {
        for (uint i = 0; i < size; ++i) {
            uint4 id = candidates[i].identity;
            if (id.x != 1) continue;
            float2 d = candidates[i].image[3] - candidates[i].image[0];
            float len = length(d);
            if (len > 1e-3f) {
                dominantDown += (d / len) * float(id.w);
            }
        }
        float domLen = length(dominantDown);
        dominantDown = domLen > 1e-3f ? (dominantDown / domLen) : float2(0.0f);
    }

    uint bestQuality = 0, bestIndex = 0;
    for (uint i = 0; i < size; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x == 0 || id.y != landmark) continue;
        if (isStrip && length(dominantDown) > 0.5f) {
            float2 d = candidates[i].image[3] - candidates[i].image[0];
            float len = length(d);
            if (len <= 1e-3f || dot(d / len, dominantDown) < 0.25f) continue;
        }
        bool better = id.w > bestQuality;
        if (!better && id.w == bestQuality && bestQuality > 0) {
            float2 a = candidates[i].image[0];
            float2 b = candidates[bestIndex].image[0];
            better = (a.x < b.x) || (a.x == b.x && a.y < b.y);
        }
        if (better) {
            bestQuality = id.w;
            bestIndex = i;
        }
    }
    if (!bestQuality) return;

    LandmarkObservation winner = candidates[bestIndex];
    if (!isStrip) {
        float tolerance = 0.3f * length(winner.image[2] - winner.image[0]);
        for (uint i = 0; i < size; ++i) {
            uint4 id = candidates[i].identity;
            if (id.x && id.y == landmark && distance(winner.image[0], candidates[i].image[0]) > tolerance) {
                selected[landmark].identity.x = 3;
                return;
            }
        }
    }
    selected[landmark] = winner;
}
