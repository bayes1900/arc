#pragma once

#include <manipulation/tasks/skill.h>

#include <string>

namespace arc {

struct AlignSkillParams {
    double stableDuration{0.2};
    double timeout{5.0};
    double targetLostTimeout{0.5};
    double gripper{1.0};
};

class AlignSkill : public Skill {
public:
    explicit AlignSkill(const AlignSkillParams& params = AlignSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "align";
    }
    void reset(double now) override {
        startTime_ = now;
        alignedSince_ = -1.0;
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
            alignedSince_ = -1.0;
            if (input.targetAge > params_.targetLostTimeout) {
                return fail_(output, TaskResult::RETRYABLE, "target lost", true);
            }
            return output;
        }
        if (input.aligned) {
            if (alignedSince_ < 0.0) {
                alignedSince_ = input.now;
            }
            if (input.now - alignedSince_ >= params_.stableDuration) {
                output.status = SkillStatus::DONE;
                output.result = TaskResult::SUCCESS;
                output.active = false;
                output.state = TaskState::DONE;
                output.detail = "align done";
                return output;
            }
            return output;
        }
        alignedSince_ = -1.0;
        if (elapsed > params_.timeout) {
            return fail_(output, TaskResult::RETRYABLE, "align timeout", true);
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::ALIGN;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = GoalMode::Grasp;
        output.detail = "align";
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

    AlignSkillParams params_;
    double startTime_{0.0};
    double alignedSince_{-1.0};
    bool entered_{false};
    std::string detail_;
};

} // arc