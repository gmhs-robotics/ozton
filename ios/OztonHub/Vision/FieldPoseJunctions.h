#ifndef FieldPoseJunctions_h
#define FieldPoseJunctions_h
#include "FieldPoseMath.h"

namespace {

struct JunctionSet {
    device const GPSJunction *points;
    device const uint *counts;
    device const StripLandmark *strips;
    uint stripCount;
};

uint sumJunctions(uint4 counts) {
    return counts.x + counts.y + counts.z + counts.w;
}

uint4 addJunctions(CameraTransform pose, float4 K, JunctionSet data, thread PoseMetrics &score,
                   thread float (&H)[6][6], thread float (&rhs)[6], bool derivatives) {
    uint4 accepted = 0;
    float3 eye = transpose(pose.rotation) * -pose.translation;
    for (uint i = 0; i < data.stripCount; ++i) {
        uint count = data.counts[i];
        if (!count) continue;
        StripLandmark strip = data.strips[i];
        if (dot(cross(strip.downward.xyz, strip.column.xyz), eye - strip.origin.xyz) <= 0) continue;
        device const GPSJunction *points = data.points + i * strip.identity.z;
        // Share the weight of one four-corner observation across the code
        // junctions on this wall. Pixel density alone should not decide the fit.
        float weight = 4.0f / float(count);
        score.points += count;
        for (uint j = 0; j < count; ++j) {
            GPSJunction point = points[j];
            float error = accumulateReprojection(pose, K, point.world.xyz, point.image,
                                                 weight, score.cost, H, rhs, derivatives);
            if (error > kPoseInlierPx) continue;
            score.squaredError += error * error;
            ++accepted[i];
        }
        score.inliers += accepted[i];
        if (accepted[i]) score.wallMask |= 1u << i;
    }
    return accepted;
}

} // namespace
#endif
