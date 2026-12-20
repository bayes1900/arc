#pragma once

#include <base/iarc.h>

namespace arc {

enum class TaskState : uint8_t {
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

enum class TaskResult : uint8_t {
    NONE = 0,
    SUCCESS = 1,
    RETRYABLE = 2,
    FATAL = 3,
};

enum class TargetFrame : uint8_t {
    WORLD = 0,
    BASE = 1,
};

enum class TargetLatchMode : uint8_t {
    NONE = 0,
    HOLD = 1,
};

} // arc
