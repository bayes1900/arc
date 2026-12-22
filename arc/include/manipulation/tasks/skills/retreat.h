#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct RetreatSkillParams {
    Vec3d startLocalOffset{0.0, 0.0, -0.02};
    Vec3d endLocalOffset{0.0, 0.0, 0.25};
    double duration{1.0};
    double holdDuration{0.1};
    double gripper{1.0};
    TargetLatchMode latch{TargetLatchMode::NONE};
};

class RetreatSkill : public Skill {
public:
    RetreatSkill(const RetreatSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "retreat";
    }
    void reset(double now) override {
        startTime_ = now;
        hasOrientation_ = false;
        lastOrientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        SkillOutput output = baseOutput_();
        Eigen::Quaterniond orientation;
        if (input.targetPoseValid && normalizedOrientation_(input.targetPose, orientation)) {
            output.eeOffset = orientation * params_.startLocalOffset;
        }
        return output;
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        const double elapsed = input.now - startTime_;
        const double deadline = params_.duration + params_.holdDuration;
        if (!hasOrientation_ && elapsed <= deadline) {
            Eigen::Quaterniond orientation;
            if (input.targetPoseValid && normalizedOrientation_(input.targetPose, orientation)) {
                lastOrientation_ = orientation;
                hasOrientation_ = true;
            }
        }
        if (!hasOrientation_) {
            if (elapsed >= deadline) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target not found");
            }
            return output;
        }
        output.eeOffset = offsetAt_(elapsed);
        if (elapsed >= deadline) {
            output = doneOutput_(output, "retreat done");
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(TaskState::RETREAT, params_.gripper, true, false, "retreat",
            Vec3d::Zero(), params_.latch);
    }
    Vec3d offsetAt_(double elapsed) const {
        const Vec3d localOffset = params_.startLocalOffset
            + (params_.endLocalOffset - params_.startLocalOffset)
                * misc::smoothStep(elapsed, params_.duration);
        return lastOrientation_ * localOffset;
    }

    RetreatSkillParams params_;
    double startTime_{0.0};
    bool hasOrientation_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
};

} // arc