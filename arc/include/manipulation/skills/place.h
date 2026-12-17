#pragma once

#include <manipulation/tasks/skill.h>

#include <algorithm>
#include <string>

namespace arc {

struct PlaceSkillParams {
    double duration{1.0};
    double liftHeight{0.05};
    double gripper{0.0};
};

class PlaceSkill : public Skill {
public:
    explicit PlaceSkill(const PlaceSkillParams& params = PlaceSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "place";
    }
    void reset(double now) override {
        startTime_ = now;
        entered_ = false;
        detail_.clear();
    }
    std::string detail() const override {
        return detail_;
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        if (input.mpcFault) {
            return fail_(output, TaskResult::FATAL, "mpc fault");
        }
        if (!entered_) {
            entered_ = true;
            return output;
        }
        const double elapsed = input.now - startTime_;
        const double fraction = std::clamp(elapsed / std::max(params_.duration, 1e-3), 0.0, 1.0);
        output.eeOffset.z() = params_.liftHeight * (1.0 - fraction);
        if (elapsed >= params_.duration) {
            output.status = SkillStatus::DONE;
            output.result = TaskResult::SUCCESS;
            output.active = false;
            output.state = TaskState::DONE;
            output.detail = "place done";
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::PLACE;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.eeOffset.z() = params_.liftHeight;
        output.goalMode = GoalMode::Grasp;
        output.detail = "place";
        return output;
    }
    SkillOutput fail_(SkillOutput output, TaskResult result, const std::string& detail) {
        detail_ = detail;
        output.status = SkillStatus::FAILED;
        output.state = TaskState::ABORT;
        output.result = result;
        output.active = false;
        output.autoRetry = false;
        output.detail = detail;
        return output;
    }

    PlaceSkillParams params_;
    double startTime_{0.0};
    bool entered_{false};
    std::string detail_;
};

} // arc