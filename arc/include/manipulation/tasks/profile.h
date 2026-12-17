#pragma once

#include <manipulation/tasks/script.h>

namespace arc {

enum class TaskControlMode : uint8_t {
    FixedRate = 0,
    SyncedPoll = 1,
};

struct TaskProfile {
    std::string name{"grasp"};
    std::vector<std::unique_ptr<Skill>> skills;
    TaskScriptConfig scriptConfig;
    TaskControlMode controlMode{TaskControlMode::FixedRate};
    bool usesTaskStatus{false};
    bool hasIntegralAxisOverride{false};
    Vec3d toolIntegralAxisInTarget{0.0, 0.0, 0.0};
    double gripperOpen{1.0};
    double gripperClosed{0.0};
};

} // arc