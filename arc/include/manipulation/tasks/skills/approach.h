#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct ApproachSkillParams : WaitAlignedSkillParams {
    bool approach{true};

    ApproachSkillParams() {
        stableDuration = 0.0;
        timeout = 10.0;
    }
};

class ApproachSkill : public WaitAlignedSkill {
public:
    ApproachSkill(const ApproachSkillParams& params)
        : WaitAlignedSkill("approach", TaskState::APPROACH_VISUAL, params.approach,
            "approach", params)
    {}
};

} // arc
