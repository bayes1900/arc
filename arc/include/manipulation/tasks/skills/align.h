#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct AlignSkillParams : WaitAlignedSkillParams {
    AlignSkillParams() {
        stableDuration = 0.2;
    }
};

class AlignSkill : public WaitAlignedSkill {
public:
    AlignSkill(const AlignSkillParams& params)
        : WaitAlignedSkill("align", TaskState::ALIGN, false, "align", params)
    {}
};

} // arc
