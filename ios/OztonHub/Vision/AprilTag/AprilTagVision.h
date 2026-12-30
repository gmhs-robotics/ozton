#ifndef AprilTagVision_h
#define AprilTagVision_h
#include "../Shared/FieldVision.h"

struct TagLandmark {
    uint4 identity; // id, low 32 code bits, high 4 code bits, reserved
};

// Robot mounts are composed on the CPU. Keep GPS world coordinates out
// of the per-tile allocation.
struct TagObservation {
    float2 image[4];
    uint4 identity;
};

#endif
