#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct ContactSkillParams {
    Vec3d startLocalOffset{0.0, 0.0, 0.25};
    Vec3d endLocalOffset{0.0, 0.0, -0.02};
    double engageDuration{0.5};
    double stableDuration{0.1};
    double holdDuration{0.4};
    double timeout{6.0};
    double targetLostTimeout{0.5};
    double alongTolerance{0.006};
    double lateralTolerance{0.025};
    double rotationTolerance{0.1};
    double gripper{0.0};
};

class ContactSkill : public Skill {
public:
    ContactSkill(const ContactSkillParams& params)
        : params_(params)
    {}
    const char* name() const override {
        return "contact";
    }
    void reset(double now) override {
        startTime_ = now;
        lastValidTime_ = -1.0;
        alignedSince_ = -1.0;
        holdStart_ = -1.0;
        holding_ = false;
        hasTarget_ = false;
        lastOrientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        SkillOutput output = baseOutput_();
        Eigen::Quaterniond orientation;
        if (input.targetValid && normalizedOrientation_(input.targetPose, orientation)) {
            output.eeOffset = orientation * params_.startLocalOffset;
        }
        return output;
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        const double elapsed = input.now - startTime_;
        if (!input.targetValid) {
            alignedSince_ = -1.0;
            holding_ = false;
            holdStart_ = -1.0;
            if (!hasTarget_ && elapsed > params_.timeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target not found");
            }
            if (hasTarget_ && input.now - lastValidTime_ > params_.targetLostTimeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target lost");
            }
            if (elapsed > params_.timeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "contact timeout");
            }
            if (hasTarget_) {
                output.eeOffset = offsetAt_(elapsed);
            }
            return output;
        }
        hasTarget_ = true;
        lastValidTime_ = input.now;
        Eigen::Quaterniond orientation;
        if (!normalizedOrientation_(input.targetPose, orientation)) {
            return failedOutput_(output, TaskResult::RETRYABLE, "invalid target orientation");
        }
        lastOrientation_ = orientation;
        output.eeOffset = offsetAt_(elapsed);
        if (elapsed > params_.timeout) {
            return failedOutput_(output, TaskResult::RETRYABLE, "contact timeout");
        }
        if (holding_) {
            if (input.now - holdStart_ >= params_.holdDuration) {
                return doneOutput_(output, "contact done");
            }
            return output;
        }
        if (elapsed < params_.engageDuration) {
            return output;
        }
        if (reached_(input, output.eeOffset, motionAxis_())) {
            if (alignedSince_ < 0.0) {
                alignedSince_ = input.now;
            }
            if (input.now - alignedSince_ >= params_.stableDuration) {
                holding_ = true;
                holdStart_ = input.now;
            }
        } else {
            alignedSince_ = -1.0;
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(TaskState::ALIGN, params_.gripper, true, false, "contact");
    }
    Vec3d offsetAt_(double elapsed) const {
        const Vec3d localOffset = params_.startLocalOffset
            + (params_.endLocalOffset - params_.startLocalOffset)
                * misc::smoothStep(elapsed, params_.engageDuration);
        return lastOrientation_ * localOffset;
    }
    Vec3d motionAxis_() const {
        const Vec3d localMotion = params_.endLocalOffset - params_.startLocalOffset;
        if (localMotion.norm() < 1e-9) {
            return (lastOrientation_ * Vec3d(0.0, 0.0, -1.0)).normalized();
        }
        return (lastOrientation_ * localMotion.normalized()).normalized();
    }
    bool reached_(const SkillInput& input, const Vec3d& eeOffset, const Vec3d& axis) const {
        const Vec3d desired = input.targetPose.position + eeOffset;
        const Vec3d error = desired - input.toolPose.position;
        if (!error.allFinite()) {
            return false;
        }
        const double along = error.dot(axis);
        const double lateral = (error - along * axis).norm();
        if (std::abs(along) > params_.alongTolerance || lateral > params_.lateralTolerance) {
            return false;
        }
        Eigen::Quaterniond toolOrientation;
        Eigen::Quaterniond targetOrientation;
        if (!normalizedOrientation_(input.toolPose, toolOrientation)
            || !normalizedOrientation_(input.targetPose, targetOrientation)) {
            return false;
        }
        const double dot = std::abs(toolOrientation.dot(targetOrientation));
        const double rotationError = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
        return rotationError <= params_.rotationTolerance;
    }
    ContactSkillParams params_;
    double startTime_{0.0};
    double lastValidTime_{-1.0};
    double alignedSince_{-1.0};
    double holdStart_{-1.0};
    bool holding_{false};
    bool hasTarget_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
};

} // arc
