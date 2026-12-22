#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct PlaceSkillParams {
    double duration{1.0};
    double liftHeight{0.05};
    double gripper{0.0};
};

class PlaceSkill : public Skill {
public:
    PlaceSkill(const PlaceSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "place";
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
        output.eeOffset.z() = params_.liftHeight * (1.0 - misc::smoothStep(elapsed, params_.duration));
        if (elapsed >= params_.duration) {
            output.eeOffset.setZero();
            output = doneOutput_(output, "place done");
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        const Vec3d offset = params_.duration > 1e-6
            ? Vec3d(0.0, 0.0, params_.liftHeight)
            : Vec3d::Zero();
        return runningOutput_(TaskState::PLACE, params_.gripper, true, false, "place",
            offset, TargetLatchMode::HOLD);
    }

    PlaceSkillParams params_;
    double startTime_{0.0};
};

} // arc