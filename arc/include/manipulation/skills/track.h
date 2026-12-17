#pragma once

#include <manipulation/tasks/skill.h>

#include <string>

namespace arc {

struct TrackSkillParams {
    double stableDuration{0.3};
    double searchTimeout{10.0};
    bool preGrasp{true};
    double gripper{1.0};
};

class TrackSkill : public Skill {
public:
    explicit TrackSkill(const TrackSkillParams& params = TrackSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "track";
    }
    void reset(double now) override {
        state_ = TaskState::SEARCH;
        searchStart_ = now;
        validSince_ = now;
        detail_.clear();
    }
    std::string detail() const override {
        return detail_;
    }
    SkillOutput initialOutput() const override {
        return baseOutput_(TaskState::SEARCH);
    }
    SkillOutput tick(const SkillInput& input) override {
        if (input.mpcFault) {
            return fail_(baseOutput_(state_), TaskResult::FATAL, "mpc fault");
        }
        if (state_ == TaskState::SEARCH) {
            if (input.targetValid) {
                state_ = TaskState::TRACK;
                validSince_ = input.now;
            } else if (input.now - searchStart_ > params_.searchTimeout) {
                return fail_(baseOutput_(TaskState::SEARCH), TaskResult::RETRYABLE, "target not found");
            }
        } else {
            if (!input.targetValid) {
                state_ = TaskState::SEARCH;
                searchStart_ = input.now;
            } else if (input.now - validSince_ >= params_.stableDuration) {
                SkillOutput output = baseOutput_(TaskState::TRACK);
                output.status = SkillStatus::DONE;
                output.result = TaskResult::SUCCESS;
                output.active = false;
                output.state = TaskState::DONE;
                output.detail = "track done";
                return output;
            }
        }
        return baseOutput_(state_);
    }

private:
    SkillOutput baseOutput_(TaskState state) const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = state;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = state == TaskState::TRACK;
        output.preGrasp = params_.preGrasp;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = GoalMode::Grasp;
        output.detail = state == TaskState::TRACK ? "track" : "search";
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

    TrackSkillParams params_;
    TaskState state_{TaskState::SEARCH};
    double searchStart_{0.0};
    double validSince_{0.0};
    std::string detail_;
};

} // arc