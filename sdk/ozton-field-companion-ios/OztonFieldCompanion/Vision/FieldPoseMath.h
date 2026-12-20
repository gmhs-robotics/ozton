#ifndef FieldPoseMath_h
#define FieldPoseMath_h
#include "FieldVision.h"

struct CameraTransform {
    float3x3 rotation;
    float3 translation;
};

inline float3 normalizedPixel(float2 point, float4 K) {
    return float3((point - K.zw) / K.xy, 1);
}

inline bool initializePose(LandmarkObservation observation, float4 K, thread CameraTransform &pose) {
    float2 p[4];
    for (uint i = 0; i < 4; ++i) p[i] = normalizedPixel(observation.image[i], K).xy;
    float2 a = p[1] - p[2], b = p[3] - p[2], c = p[0] - p[1] + p[2] - p[3];
    float det = cross2(a, b);
    if (abs(det) < 1e-8f) return false;
    float g = cross2(c, b) / det, h = cross2(a, c) / det;
    float3 w0 = observation.world[0].xyz;
    float3 wx = observation.world[1].xyz - w0;
    float3 wy = observation.world[3].xyz - w0;
    float width = length(wx), height = length(wy);
    if (min(width, height) < 0.01f) return false;
    wx /= width;
    wy /= height;
    if (abs(dot(wx, wy)) > 0.01f) return false;
    float3 hx = float3(p[1] * (1 + g) - p[0], g) / width;
    float3 hy = float3(p[3] * (1 + h) - p[0], h) / height;
    float scale = 2 / (length(hx) + length(hy));
    float3 rx = normalize(hx);
    float3 rz = normalize(cross(rx, hy)), ry = cross(rz, rx);
    pose.rotation = float3x3(rx, ry, rz) * transpose(float3x3(wx, wy, cross(wx, wy)));
    pose.translation = scale * float3(p[0], 1) - pose.rotation * w0;
    return all(isfinite(pose.translation));
}

inline bool solveNormal(thread float (&H)[6][6], thread float (&rhs)[6]) {
    for (uint i = 0; i < 6; ++i) {
        float D = H[i][i];
        for (uint k = 0; k < i; ++k) D -= H[i][k] * H[i][k];
        if (!isfinite(D) || D < 1e-5f) return false;
        H[i][i] = sqrt(D);
        for (uint j = i + 1; j < 6; ++j) {
            float l = H[j][i];
            for (uint k = 0; k < i; ++k) l -= H[j][k] * H[i][k];
            H[j][i] = l / H[i][i];
        }
        for (uint k = 0; k < i; ++k) rhs[i] -= H[i][k] * rhs[k];
        rhs[i] /= H[i][i];
    }
    for (int i = 5; i >= 0; --i) {
        for (int k = i + 1; k < 6; ++k) rhs[i] -= H[k][i] * rhs[k];
        rhs[i] /= H[i][i];
    }
    return true;
}

inline CameraTransform applyUpdate(CameraTransform pose, thread const float (&step)[6]) {
    float3 w(step[3], step[4], step[5]);
    float3 v(step[0], step[1], step[2]);
    float angle = length(w);
    float a = angle < 1e-3f ? 1 - angle * angle / 6 : sin(angle) / angle;
    float b = angle < 1e-3f ? 0.5f - angle * angle / 24 : (1 - cos(angle)) / (angle * angle);
    float c = angle < 1e-3f ? 1.0f / 6 : (1 - a) / (angle * angle);
    float3x3 W(float3(0, w.z, -w.y), float3(-w.z, 0, w.x), float3(w.y, -w.x, 0));
    float3x3 I(1.0f);
    float3x3 W2 = W * W;
    float3x3 R = I + a * W + b * W2;
    return {R * pose.rotation, R * pose.translation + (I + b * W + c * W2) * v};
}

struct PoseMetrics {
    float cost, squaredError;
    uint points, inliers, support;
    ulong mask;
    bool spansWalls;
};

// Huber objective and analytic left-increment SE(3) Jacobian. An entire landmark must
// agree before contributing to the reported support, even if a bad corner is downweighted.
inline PoseMetrics evaluatePose(CameraTransform pose, float4 K, device const LandmarkObservation *landmarks,
                                uint count, thread float (&H)[6][6], thread float (&rhs)[6]) {
    constexpr float huber = 2.5f;
    constexpr float inlierPx = 4.0f;
    PoseMetrics metrics = {};
    float3 normal = 0;
    for (uint i = 0; i < count; ++i) {
        if (landmarks[i].identity.x == 0 || landmarks[i].identity.x > 2) continue;
        uint inliers = 0;
        float squaredError = 0;
        metrics.points += 4;
        for (uint k = 0; k < 4; ++k) {
            float3 pc = pose.rotation * landmarks[i].world[k].xyz + pose.translation;
            if (!all(isfinite(pc)) || pc.z <= 0.03f) {
                metrics.cost += 10000;
                continue;
            }
            float invZ = 1 / pc.z;
            float2 projected = K.xy * (pc.xy * invZ) + K.zw;
            float2 residual = landmarks[i].image[k] - projected;
            float error = length(residual);
            float weight = error <= huber ? 1 : huber / error;
            metrics.cost += error <= huber ? 0.5f * error * error : huber * (error - 0.5f * huber);
            if (error <= inlierPx) { squaredError += error * error; ++inliers; }
            float3 du(K.x * invZ, 0, -K.x * pc.x * invZ * invZ);
            float3 dv(0, K.y * invZ, -K.y * pc.y * invZ * invZ);
            float3 ru = cross(pc, du), rv = cross(pc, dv);
            float u[6] = {du.x, du.y, du.z, ru.x, ru.y, ru.z};
            float v[6] = {dv.x, dv.y, dv.z, rv.x, rv.y, rv.z};
            for (uint row = 0; row < 6; ++row) {
                rhs[row] += weight * (u[row] * residual.x + v[row] * residual.y);
                for (uint col = 0; col <= row; ++col)
                    H[row][col] += weight * (u[row] * u[col] + v[row] * v[col]);
            }
        }
        if (inliers == 4) {
            float3 a = landmarks[i].world[1].xyz - landmarks[i].world[0].xyz;
            float3 b = landmarks[i].world[3].xyz - landmarks[i].world[0].xyz;
            float3 n = normalize(cross(a, b));
            if (metrics.support == 0) normal = n;
            else if (abs(dot(normal, n)) < 0.9f) metrics.spansWalls = true;
            metrics.squaredError += squaredError;
            metrics.inliers += inliers;
            metrics.mask |= 1ul << i;
            ++metrics.support;
        }
    }
    return metrics;
}
#endif
