#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct VerifySkillParams {
    double timeout{1.5};
    double liftHeight{0.05};
    double gripper{0.0};
};

class VerifySkill : public Skill {
public:
    VerifySkill(const VerifySkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "verify";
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
        const double elapsed = input.now - startTime_;
        if (input.objectSecured) {
            return doneOutput_(output, "verify done");
        }
        if (elapsed >= params_.timeout) {
            return failedOutput_(output, TaskResult::RETRYABLE, "verify timeout", true);
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(TaskState::VERIFY, params_.gripper, true, false, "verify",
            Vec3d(0.0, 0.0, params_.liftHeight), TargetLatchMode::HOLD);
    }

    VerifySkillParams params_;
    double startTime_{0.0};
};

} // arc