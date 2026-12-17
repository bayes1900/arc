#pragma once

#include <manipulation/tasks/skill.h>

#include <string>

namespace arc {

struct ApproachSkillParams {
    double timeout{10.0};
    double targetLostTimeout{0.5};
    bool preGrasp{true};
    double gripper{1.0};
};

class ApproachSkill : public Skill {
public:
    explicit ApproachSkill(const ApproachSkillParams& params = ApproachSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "approach";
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
        if (!input.targetValid) {
            if (input.targetAge > params_.targetLostTimeout) {
                return fail_(output, TaskResult::RETRYABLE, "target lost", true);
            }
            return output;
        }
        if (input.aligned) {
            output.status = SkillStatus::DONE;
            output.result = TaskResult::SUCCESS;
            output.active = false;
            output.state = TaskState::DONE;
            output.detail = "approach done";
            return output;
        }
        if (elapsed > params_.timeout) {
            return fail_(output, TaskResult::RETRYABLE, "approach timeout", true);
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::APPROACH_VISUAL;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = params_.preGrasp;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = GoalMode::Grasp;
        output.detail = "approach";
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

    ApproachSkillParams params_;
    double startTime_{0.0};
    bool entered_{false};
    std::string detail_;
};

} // arc