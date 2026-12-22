#ifndef GPSVision_h
#define GPSVision_h
#include "../Shared/FieldVision.h"

constant uint kMaxActiveGPSTiles = 16384;
constant uint kMaxGPSObservations = 8192;
constant uint kGPSSlotsPerStrip = 2;
constant uint kGPSMinCodeBits = 22;
constant uint kGPSMaxCodeErrors = 2;
constant float kGPSMinCodeContrast = 0.12f;

// Local black/white reference model constants for strip-coordinate contrast normalization.
// Noise floor sits well above 8-bit luma quantization (~0.004) and typical shadow read noise,
// while letting genuine shadowed strips (e.g. sep 0.08–0.11) remain readable.
constant float kGPSNoiseFloor = 0.045f;
constant float kGPSMinLocalSep = 0.07f;
constant float kGPSClippedLow = 0.04f;
constant float kGPSClippedHigh = 0.96f;
constant float kGPSMinRelativeContrast = 0.35f;
constant float kGPSAdjacentRelativeContrast = 0.45f;
constant float kGPSMaxIntraCellSpreadRatio = 0.65f;
constant int kGPSRefWindowRadius = 8;
constant uint kGPSMinRefNeighbors = 4;
constant float kPoseInlierPx = 4.0f;

struct StripLandmark {
    float4 origin;     // top of column zero
    float4 column;     // vector for one column
    float4 downward;   // vector for one row
    uint4 identity;    // id, code phase, columns, correction length and code distance (16 bits each)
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

struct PoseResult {
    float4 centerHeading;
    float4 forwardRMSE;
    float4 upInlierRatio;
    uint4 details;        // status, points, contributing landmark mask low, contributing landmark mask high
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

struct LocalContrastModel {
    float dark;
    float light;
    float sep;
    float mid;
    bool valid;
};

#endif
