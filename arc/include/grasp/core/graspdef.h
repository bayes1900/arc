#pragma once

#include <base/iarc.h>

namespace arc {

constexpr double GRASP_PI = 3.14159265358979323846;

struct GraspParams {
    Vec4d defaultJoint{Vec4d::Zero()};
    Vec4d jointMin{Vec4d(-0.5 * GRASP_PI, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * GRASP_PI, 2.6, 2.6, 2.6)};
    Vec4d jointVelMax{Vec4d(0.5236, 0.5236, 0.5236, 0.5236)};
    Vec3d toolOffset{Vec3d(0.0110, -0.0321, -0.1855)};
    Vec3d baseToolOffset{Vec3d(0.00861, 0.23321, 0.14492)};

    double minReach{0.15};
    double maxReach{0.67};
    double maxTilt{0.5};
    double minThrust{0.0};
    double maxThrust{92.0};
    double maxEeSpeed{0.25};
    double alignPositionTolerance{0.015};
    double alignRotationTolerance{0.035};
    int retryCount{3};
};

enum class GraspState : uint8_t {
    IDLE = 0,
    SEARCH = 1,
    TRACK = 2,
    APPROACH_GLOBAL = 3,
    APPROACH_VISUAL = 4,
    ALIGN = 5,
    CLOSE = 6,
    LIFT = 7,
    VERIFY = 8,
    PLACE = 9,
    RETREAT = 10,
    DONE = 11,
    ABORT = 12,
    RECOVER = 13,
};

enum class GraspResult : uint8_t {
    NONE = 0,
    SUCCESS = 1,
    RETRYABLE = 2,
    FATAL = 3,
};

enum class MpcBackendKind : uint8_t {
    FullyAct = 0,
    Underact = 1,
};

} // arc
