#include "AprilTagVision.h"

namespace {

bool isBetterTag(device const LandmarkObservation &candidate, device const LandmarkObservation &current,
                 uint currentQuality) {
    if (candidate.identity.w != currentQuality) return candidate.identity.w > currentQuality;
    for (uint i = 0; i < 4; ++i) {
        float2 a = candidate.image[i], b = current.image[i];
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
    }
    return false;
}

} // namespace

// Independent AprilTag selection: keeps one highest-quality detection per tag ID,
// and marks the slot ambiguous (identity.x = 3) when a second distinct copy appears.
kernel void aprilTagSelect(device const LandmarkObservation *candidates [[buffer(0)]],
                           device const atomic_uint &counter [[buffer(1)]],
                           device LandmarkObservation *selected [[buffer(2)]],
                           uint tagIndex [[thread_position_in_grid]]) {
    uint candidateCount = atomic_load_explicit(&counter, memory_order_relaxed);
    selected[tagIndex].identity = 0;
    uint bestQuality = 0, bestIndex = 0;
    for (uint i = 0; i < candidateCount; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x != 4 || id.y != tagIndex) continue;
        if (isBetterTag(candidates[i], candidates[bestIndex], bestQuality)) {
            bestQuality = id.w;
            bestIndex = i;
        }
    }
    if (!bestQuality) return;

    LandmarkObservation winner = candidates[bestIndex];
    float tolerance = 0.3f * length(winner.image[2] - winner.image[0]);
    for (uint i = 0; i < candidateCount; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x == 4 && id.y == tagIndex && distance(winner.image[0], candidates[i].image[0]) > tolerance) {
            selected[tagIndex].identity.x = 3;
            return;
        }
    }
    selected[tagIndex] = winner;
}
