#include "FieldVision.h"

kernel void fieldSelect(device const LandmarkObservation *gps [[buffer(0)]],
                        device const LandmarkObservation *tags [[buffer(1)]],
                        constant uint4 &counts [[buffer(2)]],
                        device LandmarkObservation *selected [[buffer(3)]],
                        uint landmark [[thread_position_in_grid]]) {
    bool isStrip = landmark < counts.z;
    device const LandmarkObservation *candidates = isStrip ? gps : tags;
    uint size = isStrip ? counts.x : counts.y;
    uint bestQuality = 0, bestIndex = 0;
    selected[landmark].identity = 0;
    for (uint i = 0; i < size; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x == 0 || id.y != landmark || id.w <= bestQuality) continue;
        bestQuality = id.w;
        bestIndex = i;
    }
    if (!bestQuality) return;

    LandmarkObservation winner = candidates[bestIndex];
    // An identical wall tag cannot occupy two disjoint image quads. Duplicate
    // nearby candidates are normal because different contour seeds trace it.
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
