#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct CloseSkillParams {
    double duration{1.0};
    double gripper{0.0};
};

class CloseSkill : public Skill {
public:
    CloseSkill(const CloseSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "close";
    }
    void reset(double now) override {
        startTime_ = now;
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        (void)input;
        return baseOutput_();
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        if (input.now - startTime_ >= params_.duration) {
            output = doneOutput_(output, "close done");
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(TaskState::CLOSE, params_.gripper, true, false, "close",
            Vec3d::Zero(), TargetLatchMode::NONE);
    }

    CloseSkillParams params_;
    double startTime_{0.0};
};

} // arc