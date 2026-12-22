#include "FieldPoseJunctions.h"

namespace {

void refinePose(thread CameraTransform &pose, float4 K, device const LandmarkObservation *landmarks,
                uint count, ulong mask) {
    float lambda = 1e-3f;
    float H[6][6] = {}, rhs[6] = {};
    PoseMetrics score = evaluatePose(pose, K, landmarks, count, mask, H, rhs);
    for (uint iteration = 0; iteration < 30; ++iteration) {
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
        PoseMetrics proposed = evaluatePose(trial, K, landmarks, count, mask, trialH, trialRhs);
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
}

bool resolvedQuad(LandmarkObservation obs) {
    // The narrow axis must resolve both rows; an accidental line fit is not a pose seed.
    float leftH = length(obs.image[3] - obs.image[0]);
    float rightH = length(obs.image[2] - obs.image[1]);
    float a = cross2(obs.image[1] - obs.image[0], obs.image[2] - obs.image[0]);
    float b = cross2(obs.image[2] - obs.image[0], obs.image[3] - obs.image[0]);
    return min(leftH, rightH) >= 5.5f && a > 0 && b > 0;
}

bool buildPoseResult(CameraTransform pose, PoseMetrics score, uint totalGPSPoints, thread PoseResult &out) {
    if (!score.inliers) return false;
    uint wallCount = popcount(score.wallMask);
    float rms = sqrt(score.squaredError / float(score.inliers));
    if (!isfinite(rms) || rms > (wallCount >= 2 ? 2.5f : 1.5f)) return false;

    float3x3 inv = transpose(pose.rotation);
    float3 center = inv * -pose.translation;
    float3 forward = inv[2];
    float forwardLengthSquared = length_squared(forward);
    if (!all(isfinite(center)) || center.z <= 0 || center.z > 5.0f ||
        !isfinite(forwardLengthSquared) || forwardLengthSquared < 1e-8f) return false;
    forward *= rsqrt(forwardLengthSquared);
    float3 up = -inv[1];
    up -= dot(up, forward) * forward;
    float upLengthSquared = length_squared(up);
    if (!isfinite(upLengthSquared) || upLengthSquared < 1e-8f ||
        length_squared(forward.xy) < 1e-4f) return false;
    up *= rsqrt(upLengthSquared);

    out.centerHeading = float4(center, atan2(-forward.x, forward.y));
    out.forwardRMSE = float4(forward, rms);
    out.upInlierRatio = float4(up, float(score.inliers) / float(totalGPSPoints));
    out.details = uint4(1, (wallCount << 16) | score.inliers, uint(score.mask), uint(score.mask >> 32));
    return true;
}

} // namespace

kernel void fieldPoseCandidates(constant FrameParameters &frame [[buffer(0)]],
                                device const LandmarkObservation *landmarks [[buffer(1)]],
                                device PoseResult *results [[buffer(2)]],
                                uint index [[thread_position_in_grid]]) {
    results[index].details = 0;
    const uint count = kGPSSlotsPerStrip * frame.counts.z;
    uint a = (index / 2) / count, b = (index / 2) % count;
    if (min(frame.intrinsics.x, frame.intrinsics.y) <= 0 ||
        landmarks[a].identity.x != 1 || landmarks[b].identity.x != 1 ||
        !resolvedQuad(landmarks[a]) || !resolvedQuad(landmarks[b])) return;

    float4 K = frame.intrinsics;
    CameraTransform pose;
    if (!initializePose(landmarks[a], K, pose)) return;
    if ((index & 1) && !reflectPlanarSeed(landmarks[a], K, pose)) return;
    results[index].details.x = 5; // A resolved seed was tested against image residuals.

    // Fit each minimal support set independently. A wrong third patch cannot drag a valid
    // pair off its solution, and a distant seed still gets a gradient from its partner.
    ulong seedMask = (1ul << a) | (1ul << b);
    refinePose(pose, K, landmarks, count, seedMask);
    PoseMetrics score = scorePose(pose, K, landmarks, count);
    if ((score.mask & seedMask) != seedMask) return;

    CameraTransform refit = pose;
    refinePose(refit, K, landmarks, count, score.mask);
    PoseMetrics refined = scorePose(refit, K, landmarks, count);
    if ((refined.mask & score.mask) == score.mask) {
        pose = refit;
        score = refined;
    }

    PoseResult result = {};
    if (buildPoseResult(pose, score, score.points, result)) results[index] = result;
}

kernel void fieldPoseSelect(constant FrameParameters &frame [[buffer(0)]],
                            device const LandmarkObservation *landmarks [[buffer(1)]],
                            device const PoseResult *results [[buffer(2)]],
                            device PoseResult &result [[buffer(3)]]) {
    result.details = 0;
    if (min(frame.intrinsics.x, frame.intrinsics.y) <= 0) { result.details.x = 2; return; }
    uint count = kGPSSlotsPerStrip * frame.counts.z;
    uint observedWalls = 0;
    for (uint i = 0; i < count; ++i)
        if (landmarks[i].identity.x == 1) observedWalls |= 1u << landmarks[i].identity.y;
    if (!observedWalls) return;

    uint hypotheses = 2 * count * count;
    uint best = hypotheses;
    bool tested = false;
    for (uint i = 0; i < hypotheses; ++i) {
        if (results[i].details.x == 5) { tested = true; continue; }
        if (results[i].details.x != 1) continue;
        if (best == hypotheses || results[i].details.y > results[best].details.y ||
            (results[i].details.y == results[best].details.y &&
             results[i].forwardRMSE.w < results[best].forwardRMSE.w)) best = i;
    }
    if (best == hypotheses) { result.details.x = tested ? 5 : 4; return; }
    PoseResult winner = results[best];
    // A single patch cannot settle a conflict with a second decoded wall. Two
    // disjoint patches from the same rail can independently corroborate a planar fit.
    if (popcount(observedWalls) > 1 && (winner.details.y >> 16) == 1 &&
        (winner.details.y & 0xFFFFu) == 4) {
        result.details.x = 5;
        return;
    }
    for (uint i = 0; i < hypotheses; ++i) {
        if (i == best || results[i].details.x != 1 || results[i].details.y != winner.details.y ||
            results[i].forwardRMSE.w > winner.forwardRMSE.w + 0.35f) continue;
        if (distance(results[i].centerHeading.xyz, winner.centerHeading.xyz) > 0.12f ||
            dot(results[i].forwardRMSE.xyz, winner.forwardRMSE.xyz) < 0.996f) {
            result.details.x = 3;
            return;
        }
    }
    winner.details.y &= 0xFFFFu;
    result = winner;
}

kernel void fieldPoseRefineJunctions(constant FrameParameters &frame [[buffer(0)]],
                                    device const LandmarkObservation *landmarks [[buffer(1)]],
                                    device const StripLandmark *strips [[buffer(2)]],
                                    device const GPSJunction *points [[buffer(3)]],
                                    device const uint *counts [[buffer(4)]],
                                    device PoseResult &result [[buffer(5)]]) {
    if (result.details.x != 1) return;
    uint measuredPoints = 0;
    for (uint i = 0; i < frame.counts.z; ++i) measuredPoints += counts[i];
    if (!measuredPoints) return;
    uint count = kGPSSlotsPerStrip * frame.counts.z;
    JunctionSet junctions = {points, counts, strips, frame.counts.z};
    float3 forward = result.forwardRMSE.xyz, up = result.upInlierRatio.xyz;
    float3x3 rotation = transpose(float3x3(cross(forward, up), -up, forward));
    CameraTransform seed = {rotation, rotation * -result.centerHeading.xyz};
    ulong mask = ulong(result.details.z) | (ulong(result.details.w) << 32);
    float4 K = frame.intrinsics;
    float H[6][6] = {}, step[6] = {};
    PoseMetrics baseline = evaluatePose(seed, K, landmarks, count, mask, H, step);
    uint rawPointCount = scorePose(seed, K, landmarks, count).points;
    uint4 observed = addJunctions(seed, K, junctions, baseline, H, step, true);
    if (!sumJunctions(observed) || !solveNormal(H, step)) return;

    // The seed is already close enough to associate the code. One local
    // reprojection update with backtracking preserves the independent inliers.
    for (uint attempt = 0; attempt < 4; ++attempt) {
        CameraTransform trial = applyUpdate(seed, step);
        float unusedH[6][6], unusedRhs[6];
        PoseMetrics score = evaluatePose(trial, K, landmarks, count, mask, unusedH, unusedRhs, false);
        uint4 accepted = addJunctions(trial, K, junctions, score, unusedH, unusedRhs, false);
        PoseResult refined = {};
        if (score.mask == mask && all(accepted >= observed) && score.cost <= baseline.cost &&
            buildPoseResult(trial, score, rawPointCount + measuredPoints, refined)) {
            refined.details.y &= 0xFFFFu;
            refined.junctionCounts = accepted;
            result = refined;
            return;
        }
        for (uint i = 0; i < 6; ++i) step[i] *= 0.5f;
    }
}
