#pragma once

#include <base/iarc.h>

namespace arc {

enum class GraspState : uint8_t {
    IDLE = 0,
    SEARCH = 1,
    TRACK = 2,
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
    UnderAct = 1,
};

enum class TargetFrame : uint8_t {
    WORLD = 0,
    BASE = 1,
};

enum class GoalMode : uint8_t {
    Grasp = 0,
    Tool = 1,
};

struct GraspParams {
    Vec4d defaultJoint{Vec4d::Zero()};
    Vec4d jointMin{Vec4d(-0.5 * __pi__, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * __pi__, 2.6, 2.6, 2.6)};
    Vec4d jointVelMax{Vec4d(0.5236, 0.5236, 0.5236, 0.5236)};
    Vec3d toolOffset{Vec3d(0.0110, -0.0321, -0.1855)};
};

} // arc
