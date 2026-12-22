#include "GPSVision.h"

namespace {

bool isBetterGPS(device const LandmarkObservation &candidate, device const LandmarkObservation &current,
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

// GPS-only strip selection: zero dependency on AprilTag buffers or counts.
kernel void gpsSelect(device const LandmarkObservation *gps [[buffer(0)]],
                      device const GPSCounters &counters [[buffer(1)]],
                      device LandmarkObservation *selected [[buffer(2)]],
                      uint landmark [[thread_position_in_grid]]) {
    selected[landmark].identity = 0;
    uint size = min(atomic_load_explicit(&counters.observations, memory_order_relaxed), kMaxGPSObservations);
    uint stripIndex = landmark / kGPSSlotsPerStrip;
    uint subSlot = landmark % kGPSSlotsPerStrip;

    // First pick the highest-quality validated segment on this wall.
    uint bestQuality = 0, bestIndex = 0;
    for (uint i = 0; i < size; ++i) {
        uint4 id = gps[i].identity;
        if (id.x != 1 || id.y != stripIndex) continue;
        if (isBetterGPS(gps[i], gps[bestIndex], bestQuality)) {
            bestQuality = id.w;
            bestIndex = i;
        }
    }
    if (!bestQuality) return;
    if (subSlot == 0) {
        selected[landmark] = gps[bestIndex];
        return;
    }

    // Secondary slot: retain a non-overlapping, orientation-consistent segment on the same
    // wall (e.g., on either side of an occluding goal or rail) to widen the pose lever arm.
    LandmarkObservation primary = gps[bestIndex];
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
        uint4 id = gps[i].identity;
        if (id.x != 1 || id.y != stripIndex) continue;
        float2 d = gps[i].image[3] - gps[i].image[0];
        float dLen = length(d);
        if (dLen <= 1e-3f || dot(d / dLen, primaryDown) < 0.5f) continue;

        float cStart = gps[i].world[0].w;
        float cBits = gps[i].world[1].w;
        float cEnd = cStart + cBits;
        float overlap = min(pEnd, cEnd) - max(pStart, cStart);
        if (overlap >= 0) continue;
        float xa = dot(startMidpoint(gps[i]) - imageStart, axis);
        float xb = dot(endMidpoint(gps[i]) - imageStart, axis);
        if (min(span, max(xa, xb)) > max(0.0f, min(xa, xb))) continue;

        if (isBetterGPS(gps[i], gps[secondIndex], secondQuality)) {
            secondQuality = id.w;
            secondIndex = i;
        }
    }
    if (!secondQuality) return;
    selected[landmark] = gps[secondIndex];
}
