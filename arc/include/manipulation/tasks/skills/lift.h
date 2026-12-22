#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct LiftSkillParams {
    double duration{1.0};
    double minDuration{0.3};
    double liftHeight{0.05};
    double gripper{0.0};
};

class LiftSkill : public Skill {
public:
    LiftSkill(const LiftSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "lift";
    }
    void reset(double now) override {
        startTime_ = now;
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        (void)input;
        return outputAt_(0.0);
    }
    SkillOutput tick(const SkillInput& input) override {
        const double elapsed = input.now - startTime_;
        SkillOutput output = outputAt_(elapsed);
        if ((input.objectSecured && elapsed >= params_.minDuration) || elapsed >= params_.duration) {
            output.eeOffset = Vec3d(0.0, 0.0, params_.liftHeight);
            output = doneOutput_(output, "lift done");
        }
        return output;
    }

private:
    SkillOutput outputAt_(double elapsed) const {
        return runningOutput_(TaskState::LIFT, params_.gripper, true, false, "lift",
            Vec3d(0.0, 0.0, params_.liftHeight * misc::smoothStep(elapsed, params_.duration)),
            TargetLatchMode::HOLD);
    }

    LiftSkillParams params_;
    double startTime_{0.0};
};

} // arc