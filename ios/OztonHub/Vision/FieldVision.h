#ifndef FieldVision_h
#define FieldVision_h
#include <metal_stdlib>
using namespace metal;

constant uint kMaxActiveGPSTiles = 16384;
constant uint kMaxGPSObservations = 8192;
constant uint kGPSSlotsPerStrip = 2;
constant uint kGPSMinCodeBits = 22;
constant uint kGPSMaxCodeErrors = 2;
constant float kGPSMinCodeContrast = 0.12f;
constant float kPoseInlierPx = 4.0f;

struct FrameParameters {
    float4 intrinsics; // fx, fy, cx, cy in upright pixel coordinates. Zero focal length means no calibration.
    uint4 counts;      // quarter-turns CW (0..3), luma input (0 RGB, 1 video range, 2 full range), number of GPS strips, number of robot tag codes
};

struct StripLandmark {
    float4 origin;     // top of column zero
    float4 column;     // vector for one column
    float4 downward;   // vector for one row
    uint4 identity;    // id, code phase, columns, correction length and code distance (16 bits each)
};

struct TagLandmark {
    float4 world[4];
    uint4 identity;    // id, low 32 code bits, high 4 code bits, reserved
};

struct ActiveGPSTile {
    float2 origin;
    float2 tangent;
};

struct GPSCounters {
    atomic_uint activeTiles;
    atomic_uint observations;
    atomic_uint ambiguous;
    atomic_uint decoded;
};

struct LandmarkObservation {
    float2 image[4];   // corresponding to the same order as world
    float4 world[4];
    uint4 identity;    // kind (1 strip, 4 robot tag), map index, id, quality
};

struct PoseResult {
    float4 centerHeading;
    float4 forwardRMSE;
    float4 upInlierRatio;
    uint4 details; // status, points, contributing landmark mask low, contributing landmark mask high
    uint4 junctionCounts; // accepted center-code correspondences by strip index
};

struct VerifiedStrip {
    float2 image[4];
    uint4 span; // strip ID (zero when absent), first column, column count, reserved
};

struct GPSJunction {
    float4 world;
    float2 image;
};

constexpr sampler linearPixels(coord::pixel, address::clamp_to_edge, filter::linear);

inline float lumaAt(texture2d<half, access::sample> luma, float2 p) {
    return float(luma.sample(linearPixels, p + 0.5f).r);
}

inline bool inImage(texture2d<half, access::sample> luma, float2 p, float margin = 0.0f) {
    return all(p >= margin) && all(p <= float2(luma.get_width() - 1, luma.get_height() - 1) - margin);
}

inline float cross2(float2 a, float2 b) {
    return a.x * b.y - a.y * b.x;
}

inline bool quadHomography(thread const float2 p[4], thread float3x3 &H) {
    float2 a = p[1] - p[2], b = p[3] - p[2];
    float2 c = p[0] - p[1] + p[2] - p[3];
    float d = cross2(a, b);
    if (abs(d) < 40) return false;
    float g = cross2(c, b) / d, h = cross2(a, c) / d;
    H = float3x3(float3(p[1] * (1 + g) - p[0], g),
                 float3(p[3] * (1 + h) - p[0], h), float3(p[0], 1));
    return true;
}

inline float2 warpQuad(float3x3 H, float2 p) {
    float3 q = H * float3(p, 1);
    return q.xy / q.z;
}

#endif
