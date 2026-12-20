#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct TrackSkillParams {
    double stableDuration{0.3};
    double searchTimeout{10.0};
    bool approach{true};
    double gripper{1.0};
};

class TrackSkill : public Skill {
public:
    TrackSkill(const TrackSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "track";
    }
    void reset(double now) override {
        state_ = TaskState::SEARCH;
        searchStart_ = now;
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        (void)input;
        return baseOutput_(TaskState::SEARCH);
    }
    SkillOutput tick(const SkillInput& input) override {
        if (state_ == TaskState::SEARCH) {
            if (input.targetValid) {
                state_ = TaskState::TRACK;
                validSince_ = input.now;
            } else if (input.now - searchStart_ > params_.searchTimeout) {
                return failedOutput_(baseOutput_(TaskState::SEARCH), TaskResult::RETRYABLE, "target not found");
            }
        } else {
            if (!input.targetValid) {
                state_ = TaskState::SEARCH;
            } else if (input.now - validSince_ >= params_.stableDuration) {
                return doneOutput_(baseOutput_(TaskState::TRACK), "track done");
            }
        }
        return baseOutput_(state_);
    }

private:
    SkillOutput baseOutput_(TaskState state) const {
        return runningOutput_(state, params_.gripper, state == TaskState::TRACK, params_.approach,
            state == TaskState::TRACK ? "track" : "search");
    }

    TrackSkillParams params_;
    TaskState state_{TaskState::SEARCH};
    double searchStart_{0.0};
    double validSince_{0.0};
};

} // arc