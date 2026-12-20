#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct ReachSkillParams {
    Vec3d approachAxisInTarget{Vec3d(0.0, 0.0, -1.0)};
    double approachDistance{0.25};
    Vec3d endOffsetInTarget{Vec3d::Zero()};
    double stableDuration{0.15};
    double timeout{10.0};
    double targetLostTimeout{0.5};
    double gripper{1.0};
};

class ReachSkill : public Skill {
public:
    ReachSkill(const ReachSkillParams& params)
        : params_(params)
        , approachAxis_(params.approachAxisInTarget.allFinite()
            && params.approachAxisInTarget.norm() >= 1e-6
            ? params.approachAxisInTarget.normalized()
            : Vec3d::Zero())
    {}
    const char* name() const override {
        return "reach";
    }
    void reset(double now) override {
        startTime_ = now;
        lastValidTime_ = -1.0;
        alignedSince_ = -1.0;
        hasTarget_ = false;
        lastOrientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        SkillOutput output = baseOutput_();
        Eigen::Quaterniond orientation;
        if (input.targetValid && targetOrientation_(input, orientation)) {
            output.eeOffset = reachOffset_(orientation);
        }
        return output;
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        if (!input.targetValid) {
            alignedSince_ = -1.0;
            if (!hasTarget_ && input.now - startTime_ > params_.timeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target not found");
            }
            if (hasTarget_ && input.now - lastValidTime_ > params_.targetLostTimeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target lost");
            }
            if (input.now - startTime_ > params_.timeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "reach timeout");
            }
            output.state = hasTarget_ ? TaskState::APPROACH_VISUAL : TaskState::TRACK;
            if (hasTarget_) {
                output.eeOffset = reachOffset_(lastOrientation_);
            }
            return output;
        }
        hasTarget_ = true;
        lastValidTime_ = input.now;
        Eigen::Quaterniond orientation;
        if (!targetOrientation_(input, orientation)) {
            return failedOutput_(output, TaskResult::RETRYABLE, "invalid target orientation");
        }
        lastOrientation_ = orientation;
        output.eeOffset = reachOffset_(lastOrientation_);
        output.state = TaskState::APPROACH_VISUAL;
        if (input.now - startTime_ > params_.timeout) {
            return failedOutput_(output, TaskResult::RETRYABLE, "reach timeout");
        }
        if (input.aligned) {
            if (alignedSince_ < 0.0) {
                alignedSince_ = input.now;
            }
            if (input.now - alignedSince_ >= params_.stableDuration) {
                return doneOutput_(output, "reach done");
            }
        } else {
            alignedSince_ = -1.0;
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(TaskState::APPROACH_VISUAL, params_.gripper, true, false, "reach");
    }
    bool targetOrientation_(const SkillInput& input, Eigen::Quaterniond& orientation) const {
        if (!normalizedOrientation_(input.targetPose, orientation)) {
            return false;
        }
        return approachAxis_.norm() >= 1e-6;
    }
    Vec3d reachOffset_(const Eigen::Quaterniond& orientation) const {
        const Vec3d localOffset = params_.endOffsetInTarget
            - params_.approachDistance * approachAxis_;
        return orientation * localOffset;
    }

    ReachSkillParams params_;
    Vec3d approachAxis_{Vec3d::Zero()};
    double startTime_{0.0};
    double lastValidTime_{-1.0};
    double alignedSince_{-1.0};
    bool hasTarget_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
};

} // arc
