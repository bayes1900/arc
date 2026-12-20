#pragma once

#include <manipulation/config/tasks.h>
#include <manipulation/tasks/script.h>

namespace arc {

struct TaskProfile {
    std::vector<std::unique_ptr<Skill>> skills;
    TaskScriptConfig scriptConfig;
    bool usesObjectVerifier{false};
    GoalSpec goal;
    GripperConfig gripper;
    VerifyConfig verify;
};

} // arc
