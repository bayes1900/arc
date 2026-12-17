#pragma once

#include <manipulation/tasks/skill.h>

#include <string>

namespace arc {

struct VerifySkillParams {
    double timeout{1.5};
    double liftHeight{0.05};
    double gripper{0.0};
};

class VerifySkill : public Skill {
public:
    explicit VerifySkill(const VerifySkillParams& params = VerifySkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "verify";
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
            return fail_(output, TaskResult::FATAL, "mpc fault", false);
        }
        if (!entered_) {
            entered_ = true;
            return output;
        }
        const double elapsed = input.now - startTime_;
        if (input.objectSecured) {
            output.status = SkillStatus::DONE;
            output.result = TaskResult::SUCCESS;
            output.active = false;
            output.state = TaskState::DONE;
            output.detail = "verify done";
            return output;
        }
        if (elapsed >= params_.timeout) {
            return fail_(output, TaskResult::RETRYABLE, "verify timeout", true);
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::VERIFY;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.eeOffset.z() = params_.liftHeight;
        output.goalMode = GoalMode::Grasp;
        output.detail = "verify";
        return output;
    }
    SkillOutput fail_(SkillOutput output, TaskResult result, const std::string& detail, bool autoRetry) {
        detail_ = detail;
        output.status = SkillStatus::FAILED;
        output.state = TaskState::ABORT;
        output.result = result;
        output.active = false;
        output.autoRetry = autoRetry;
        output.detail = detail;
        return output;
    }

    VerifySkillParams params_;
    double startTime_{0.0};
    bool entered_{false};
    std::string detail_;
};

} // arc