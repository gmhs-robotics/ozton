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

    uint bestQuality = 0, bestIndex = 0;
    for (uint i = 0; i < size; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x == 0 || id.y != landmark) continue;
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
