#include "FieldVision.h"

namespace {

bool isBetter(device const LandmarkObservation &candidate, device const LandmarkObservation &current,
              uint currentQuality) {
    if (candidate.identity.w != currentQuality) return candidate.identity.w > currentQuality;
    for (uint i = 0; i < 4; ++i) {
        float2 a = candidate.image[i], b = current.image[i];
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
    }
    return false;
}

float2 startMidpoint(LandmarkObservation patch) { return 0.5f * (patch.image[0] + patch.image[3]); }
float2 endMidpoint(LandmarkObservation patch) { return 0.5f * (patch.image[1] + patch.image[2]); }

} // namespace

kernel void fieldSelect(device const LandmarkObservation *gps [[buffer(0)]],
                        device const LandmarkObservation *tags [[buffer(1)]],
                        device const GPSCounters &counters [[buffer(2)]],
                        constant uint4 &counts [[buffer(3)]], // reserved, tagGridCount, gpsStripCount, detectRobotTags
                        device LandmarkObservation *selected [[buffer(4)]],
                        uint landmark [[thread_position_in_grid]]) {
    selected[landmark].identity = 0;
    uint gpsSlotCount = kGPSSlotsPerStrip * counts.z;
    bool isStrip = landmark < gpsSlotCount;
    if (!isStrip && counts.w == 0) return;

    device const LandmarkObservation *candidates = isStrip ? gps : tags;
    uint size = isStrip
        ? min(atomic_load_explicit(&counters.observations, memory_order_relaxed), kMaxGPSObservations)
        : counts.y;

    if (isStrip) {
        uint stripIndex = landmark / kGPSSlotsPerStrip;
        uint subSlot = landmark % kGPSSlotsPerStrip;

        // First pick the highest-quality validated segment on this wall.
        uint bestQuality = 0, bestIndex = 0;
        for (uint i = 0; i < size; ++i) {
            uint4 id = candidates[i].identity;
            if (id.x != 1 || id.y != stripIndex) continue;
            if (isBetter(candidates[i], candidates[bestIndex], bestQuality)) {
                bestQuality = id.w;
                bestIndex = i;
            }
        }
        if (!bestQuality) return;
        if (subSlot == 0) {
            selected[landmark] = candidates[bestIndex];
            return;
        }

        // Secondary slot: retain a non-overlapping, orientation-consistent segment on the same
        // wall (e.g., on either side of an occluding goal or rail) to widen the pose lever arm.
        LandmarkObservation primary = candidates[bestIndex];
        float2 primaryDown = primary.image[3] - primary.image[0];
        float primaryDownLen = length(primaryDown);
        if (primaryDownLen <= 1e-3f) return;
        primaryDown /= primaryDownLen;

        float pStart = primary.world[0].w;
        float pBits = primary.world[1].w;
        float pEnd = pStart + pBits;
        float2 imageStart = startMidpoint(primary);
        float2 imageSpan = endMidpoint(primary) - imageStart;
        float span = length(imageSpan);
        if (span < 1e-3f) return;
        float2 axis = imageSpan / span;

        uint secondQuality = 0, secondIndex = 0;
        for (uint i = 0; i < size; ++i) {
            uint4 id = candidates[i].identity;
            if (id.x != 1 || id.y != stripIndex) continue;
            float2 d = candidates[i].image[3] - candidates[i].image[0];
            float dLen = length(d);
            if (dLen <= 1e-3f || dot(d / dLen, primaryDown) < 0.5f) continue;

            float cStart = candidates[i].world[0].w;
            float cBits = candidates[i].world[1].w;
            float cEnd = cStart + cBits;
            float overlap = min(pEnd, cEnd) - max(pStart, cStart);
            if (overlap >= 0) continue;
            float xa = dot(startMidpoint(candidates[i]) - imageStart, axis);
            float xb = dot(endMidpoint(candidates[i]) - imageStart, axis);
            if (min(span, max(xa, xb)) > max(0.0f, min(xa, xb))) continue;

            if (isBetter(candidates[i], candidates[secondIndex], secondQuality)) {
                secondQuality = id.w;
                secondIndex = i;
            }
        }
        if (!secondQuality) return;
        selected[landmark] = candidates[secondIndex];
        return;
    }

    uint bestQuality = 0, bestIndex = 0;
    for (uint i = 0; i < size; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x == 0 || id.y != landmark) continue;
        if (isBetter(candidates[i], candidates[bestIndex], bestQuality)) {
            bestQuality = id.w;
            bestIndex = i;
        }
    }
    if (!bestQuality) return;

    LandmarkObservation winner = candidates[bestIndex];
    float tolerance = 0.3f * length(winner.image[2] - winner.image[0]);
    for (uint i = 0; i < size; ++i) {
        uint4 id = candidates[i].identity;
        if (id.x && id.y == landmark && distance(winner.image[0], candidates[i].image[0]) > tolerance) {
            selected[landmark].identity.x = 3;
            return;
        }
    }
    selected[landmark] = winner;
}
