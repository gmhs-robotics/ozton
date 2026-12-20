#include "FieldPoseMath.h"

kernel void fieldPoseCandidates(constant FrameParameters &frame [[buffer(0)]],
                                device const LandmarkObservation *landmarks [[buffer(1)]],
                                device PoseResult *results [[buffer(2)]],
                                uint index [[thread_position_in_grid]]) {
    results[index].details = 0;
    float4 K = frame.intrinsics;
    if (min(K.x, K.y) <= 0 || landmarks[index].identity.x == 0 || landmarks[index].identity.x > 2) return;
    const uint count = frame.counts.y + frame.counts.z;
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
    // Reject planar-only evidence because two substantially different camera poses can
    // explain a small or distant planar target under image noise.
    if (score.support < 2 || !score.spansWalls || score.inliers * 4 < score.points * 3) return;
    float rms = sqrt(score.squaredError / float(score.inliers));
    if (!isfinite(rms) || rms > 2.5f) return;
    float3x3 inv = transpose(pose.rotation);
    float3 center = inv * -pose.translation;
    float3 forward = inv[2];
    float forwardLengthSquared = length_squared(forward);
    if (!all(isfinite(center)) || center.z <= 0.03f || center.z > 5.0f ||
        !isfinite(forwardLengthSquared) || forwardLengthSquared < 1e-8f) return;
    forward *= rsqrt(forwardLengthSquared);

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
    uint count = frame.counts.y + frame.counts.z;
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
