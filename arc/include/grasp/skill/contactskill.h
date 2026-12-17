#pragma once

#include <grasp/skill/skill.h>

#include <algorithm>
#include <string>

namespace arc {

struct ContactSkillParams {
    Vec3d engageAxisInTarget{Vec3d(0.0, 0.0, -1.0)};
    double startOffset{-0.25};
    double endOffset{0.02};
    bool useLocalOffsets{false};
    Vec3d startLocalOffset{Vec3d::Zero()};
    Vec3d endLocalOffset{Vec3d::Zero()};
    double engageDuration{0.5};
    double stableDuration{0.1};
    double holdDuration{0.4};
    double timeout{6.0};
    double targetLostTimeout{0.5};
    double alongTolerance{0.006};
    double lateralTolerance{0.025};
    double rotationTolerance{0.1};
    bool completeOnTaskSuccess{false};
    double gripper{0.0};
};

class ContactSkill : public Skill {
public:
    explicit ContactSkill(const ContactSkillParams& params = ContactSkillParams())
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
        hasOrientation_ = false;
        lastOrientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
        lastAxis_.setZero();
        detail_.clear();
    }
    std::string detail() const override {
        return detail_;
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        if (input.mpcFault) {
            return fail_(output, GraspResult::FATAL, "mpc fault");
        }
        const double elapsed = input.now - startTime_;
        if (!input.targetValid) {
            if (!hasTarget_ && elapsed > params_.timeout) {
                return fail_(output, GraspResult::RETRYABLE, "target not found");
            }
            if (hasTarget_ && input.now - lastValidTime_ > params_.targetLostTimeout) {
                return fail_(output, GraspResult::RETRYABLE, "target lost");
            }
            if (hasOrientation_) {
                output.eeOffset = offsetAt_(elapsed);
            }
            return output;
        }
        hasTarget_ = true;
        lastValidTime_ = input.now;
        Eigen::Quaterniond orientation;
        if (!targetOrientation_(input, orientation)) {
            return fail_(output, GraspResult::RETRYABLE, "invalid target orientation");
        }
        lastOrientation_ = orientation;
        hasOrientation_ = true;
        const Vec3d axis = params_.useLocalOffsets ? Vec3d::Zero()
            : (orientation * params_.engageAxisInTarget).normalized();
        if (!params_.useLocalOffsets) {
            lastAxis_ = axis;
        }
        output.eeOffset = offsetAt_(elapsed);
        output.state = GraspState::ALIGN;
        if (elapsed > params_.timeout) {
            return fail_(output, GraspResult::RETRYABLE, "contact timeout");
        }
        if (holding_) {
            if (input.now - holdStart_ >= params_.holdDuration) {
                output.status = SkillStatus::DONE;
                output.result = GraspResult::SUCCESS;
                output.active = false;
                output.state = GraspState::DONE;
                output.detail = "contact done";
                return output;
            }
            return output;
        }
        if (elapsed < params_.engageDuration) {
            return output;
        }
        if (params_.completeOnTaskSuccess && input.taskSuccess) {
            if (!holding_) {
                holding_ = true;
                holdStart_ = input.now;
            }
        } else if (reached_(input, output.eeOffset, motionAxis_())) {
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
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = GraspState::ALIGN;
        output.result = GraspResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = GoalMode::Tool;
        output.detail = "contact";
        return output;
    }
    SkillOutput fail_(SkillOutput output, GraspResult result, const std::string& detail) {
        detail_ = detail;
        output.status = SkillStatus::FAILED;
        output.state = GraspState::ABORT;
        output.result = result;
        output.active = false;
        output.detail = detail;
        return output;
    }
    double smoothStep_(double elapsed) const {
        if (params_.engageDuration <= 1e-6) {
            return 1.0;
        }
        const double fraction = std::clamp(elapsed / params_.engageDuration, 0.0, 1.0);
        return fraction * fraction * (3.0 - 2.0 * fraction);
    }
    Vec3d offsetAt_(double elapsed) const {
        if (params_.useLocalOffsets) {
            const Vec3d localOffset = params_.startLocalOffset
                + (params_.endLocalOffset - params_.startLocalOffset) * smoothStep_(elapsed);
            return lastOrientation_ * localOffset;
        }
        const double offset = params_.startOffset
            + (params_.endOffset - params_.startOffset) * smoothStep_(elapsed);
        return offset * lastAxis_;
    }
    Vec3d motionAxis_() const {
        if (!params_.useLocalOffsets) {
            return lastAxis_;
        }
        const Vec3d localMotion = params_.endLocalOffset - params_.startLocalOffset;
        if (localMotion.norm() < 1e-9) {
            return (lastOrientation_ * Vec3d(0.0, 0.0, -1.0)).normalized();
        }
        return (lastOrientation_ * localMotion.normalized()).normalized();
    }
    bool reached_(const SkillInput& input, const Vec3d& eeOffset, const Vec3d& axis) const {
        const Vec3d desired = input.targetPosition + eeOffset;
        const Vec3d error = desired - input.toolPosition;
        if (!error.allFinite()) {
            return false;
        }
        const double along = error.dot(axis);
        const double lateral = (error - along * axis).norm();
        if (along > params_.alongTolerance || lateral > params_.lateralTolerance) {
            return false;
        }
        Eigen::Quaterniond toolOrientation = input.toolOrientation;
        Eigen::Quaterniond targetOrientation = input.targetOrientation;
        if (!toolOrientation.coeffs().allFinite() || toolOrientation.squaredNorm() < 1e-6
            || !targetOrientation.coeffs().allFinite() || targetOrientation.squaredNorm() < 1e-6) {
            return false;
        }
        toolOrientation.normalize();
        targetOrientation.normalize();
        const double dot = std::abs(toolOrientation.dot(targetOrientation));
        const double rotationError = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
        return rotationError <= params_.rotationTolerance;
    }
    bool targetOrientation_(const SkillInput& input, Eigen::Quaterniond& orientation) const {
        orientation = input.targetOrientation;
        if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-6) {
            return false;
        }
        orientation.normalize();
        if (!params_.useLocalOffsets) {
            const Vec3d axis = orientation * params_.engageAxisInTarget;
            if (!axis.allFinite() || axis.norm() < 1e-6) {
                return false;
            }
        }
        return true;
    }

    ContactSkillParams params_;
    double startTime_{0.0};
    double lastValidTime_{-1.0};
    double alignedSince_{-1.0};
    double holdStart_{-1.0};
    bool holding_{false};
    bool hasTarget_{false};
    bool hasOrientation_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
    Vec3d lastAxis_{Vec3d::Zero()};
    std::string detail_;
};

} // arc