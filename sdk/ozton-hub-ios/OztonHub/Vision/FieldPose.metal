#include "FieldPoseMath.h"

namespace {

// Validate that a single-wall strip patch has enough resolved pixel height, horizontal
// span, and convex image area to anchor a trustworthy planar homography without guessing.
bool singleWallGeometryValid(LandmarkObservation obs, float3 center, float3 forward) {
    float leftH = length(obs.image[3] - obs.image[0]);
    float rightH = length(obs.image[2] - obs.image[1]);
    float topW = length(obs.image[1] - obs.image[0]);
    float botW = length(obs.image[2] - obs.image[3]);
    if (min(leftH, rightH) < 5.5f || min(topW, botW) < 40.0f) return false;

    float area1 = cross2(obs.image[1] - obs.image[0], obs.image[2] - obs.image[0]);
    float area2 = cross2(obs.image[2] - obs.image[0], obs.image[3] - obs.image[0]);
    if (area1 <= 0.0f || area2 <= 0.0f || 0.5f * (area1 + area2) < 260.0f) return false;

    // Require camera to lie on the field-facing side of the strip and not at a grazing angle.
    float3 w0 = obs.world[0].xyz;
    float3 wx = obs.world[1].xyz - w0;
    float3 wy = obs.world[3].xyz - w0;
    float3 inwardNormal = normalize(cross(wy, wx));
    if (dot(inwardNormal, center - w0) < 0.08f) return false;
    if (dot(forward, inwardNormal) > -0.15f) return false;
    if (abs(center.x) > 6.0f || abs(center.y) > 6.0f) return false;
    return true;
}

} // namespace

kernel void fieldPoseCandidates(constant FrameParameters &frame [[buffer(0)]],
                                device const LandmarkObservation *landmarks [[buffer(1)]],
                                device PoseResult *results [[buffer(2)]],
                                uint index [[thread_position_in_grid]]) {
    results[index].details = 0;
    float4 K = frame.intrinsics;
    if (min(K.x, K.y) <= 0 || landmarks[index].identity.x != 1) return;
    const uint count = frame.counts.z;
    CameraTransform pose;
    if (!initializePose(landmarks[index], K, pose)) return;

    float lambda = 1e-3f;
    float H[6][6] = {}, rhs[6] = {};
    PoseMetrics score = evaluatePose(pose, K, landmarks, count, H, rhs);
    for (uint iteration = 0; iteration < 35; ++iteration) {
        float factor[6][6], step[6];
        for (uint i = 0; i < 6; ++i) {
            step[i] = rhs[i];
            for (uint j = 0; j <= i; ++j) factor[i][j] = H[i][j];
            factor[i][i] += lambda * max(1.0f, H[i][i]);
        }
        if (!solveNormal(factor, step)) break;
        float change = length(float3(step[0], step[1], step[2])) + length(float3(step[3], step[4], step[5]));
        if (!isfinite(change) || change < 1e-6f) break;
        CameraTransform trial = applyUpdate(pose, step);
        float trialH[6][6] = {}, trialRhs[6] = {};
        PoseMetrics proposed = evaluatePose(trial, K, landmarks, count, trialH, trialRhs);
        if (proposed.cost < score.cost) {
            pose = trial;
            score = proposed;
            for (uint i = 0; i < 6; ++i) {
                rhs[i] = trialRhs[i];
                for (uint j = 0; j <= i; ++j) H[i][j] = trialH[i][j];
            }
            lambda = max(1e-6f, lambda * 0.3f);
        } else {
            lambda *= 8;
            if (lambda > 1e6f) break;
        }
    }

    if (score.support < 1) return;
    bool multiWall = score.support >= 2 && score.spansWalls;
    if (multiWall) {
        if (score.inliers * 4 < score.points * 3) return;
    } else {
        if (score.inliers < score.points) return;
    }

    float rms = sqrt(score.squaredError / float(score.inliers));
    float maxRms = multiWall ? 2.5f : 1.5f;
    if (!isfinite(rms) || rms > maxRms) return;

    float3x3 inv = transpose(pose.rotation);
    float3 center = inv * -pose.translation;
    float3 forward = inv[2];
    float forwardLengthSquared = length_squared(forward);
    if (!all(isfinite(center)) || center.z <= 0.03f || center.z > 5.0f ||
        !isfinite(forwardLengthSquared) || forwardLengthSquared < 1e-8f) return;
    forward *= rsqrt(forwardLengthSquared);

    if (!multiWall && !singleWallGeometryValid(landmarks[index], center, forward)) return;

    // Remove rotation drift from the basis that will be sent to the Hub.
    float3 up = -inv[1];
    up -= dot(up, forward) * forward;
    float upLengthSquared = length_squared(up);
    if (!isfinite(upLengthSquared) || upLengthSquared < 1e-8f ||
        length_squared(forward.xy) < 1e-4f) return;
    up *= rsqrt(upLengthSquared);

    PoseResult result;
    result.centerHeading = float4(center, atan2(-forward.x, forward.y));
    result.forwardRMSE = float4(forward, rms);
    result.upInlierRatio = float4(up, float(score.inliers) / float(score.points));
    result.details = uint4(1, score.inliers, uint(score.mask), uint(score.mask >> 32));
    results[index] = result;
}

kernel void fieldPoseSelect(constant FrameParameters &frame [[buffer(0)]],
                            device const LandmarkObservation *landmarks [[buffer(1)]],
                            device const PoseResult *results [[buffer(2)]],
                            device PoseResult &result [[buffer(3)]]) {
    result.details = 0;
    if (min(frame.intrinsics.x, frame.intrinsics.y) <= 0) { result.details.x = 2; return; }
    uint count = frame.counts.z;
    uint best = count;
    for (uint i = 0; i < count; ++i) {
        if (landmarks[i].identity.x == 3) { result.details.x = 3; return; }
        if (results[i].details.x == 0) continue;
        if (best == count || results[i].details.y > results[best].details.y ||
            (results[i].details.y == results[best].details.y &&
             results[i].forwardRMSE.w < results[best].forwardRMSE.w)) best = i;
    }
    if (best == count) return;
    PoseResult winner = results[best];
    for (uint i = 0; i < count; ++i) {
        if (i == best || results[i].details.x == 0 || results[i].details.y != winner.details.y ||
            results[i].forwardRMSE.w > winner.forwardRMSE.w + 0.35f) continue;
        if (distance(results[i].centerHeading.xyz, winner.centerHeading.xyz) > 0.12f ||
            dot(results[i].forwardRMSE.xyz, winner.forwardRMSE.xyz) < 0.996f) {
            result.details.x = 3;
            return;
        }
    }
    result = winner;
}
