#pragma once

#include <grasp/skill/skill.h>

#include <algorithm>
#include <string>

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
    explicit ReachSkill(const ReachSkillParams& params = ReachSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "reach";
    }
    void reset(double now) override {
        startTime_ = now;
        lastValidTime_ = -1.0;
        alignedSince_ = -1.0;
        hasTarget_ = false;
        hasOrientation_ = false;
        lastOrientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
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
        if (!input.targetValid) {
            if (!hasTarget_ && input.now - startTime_ > params_.timeout) {
                return fail_(output, GraspResult::RETRYABLE, "target not found");
            }
            if (hasTarget_ && input.now - lastValidTime_ > params_.targetLostTimeout) {
                return fail_(output, GraspResult::RETRYABLE, "target lost");
            }
            output.state = hasTarget_ ? GraspState::APPROACH_VISUAL : GraspState::TRACK;
            if (hasOrientation_) {
                output.eeOffset = reachOffset_(lastOrientation_);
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
        output.eeOffset = reachOffset_(lastOrientation_);
        output.state = GraspState::APPROACH_VISUAL;
        if (input.aligned) {
            if (alignedSince_ < 0.0) {
                alignedSince_ = input.now;
            }
            if (input.now - alignedSince_ >= params_.stableDuration) {
                output.status = SkillStatus::DONE;
                output.result = GraspResult::SUCCESS;
                output.active = false;
                output.state = GraspState::DONE;
                output.detail = "reach done";
                return output;
            }
        } else {
            alignedSince_ = -1.0;
        }
        if (input.now - startTime_ > params_.timeout) {
            return fail_(output, GraspResult::RETRYABLE, "reach timeout");
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = GraspState::APPROACH_VISUAL;
        output.result = GraspResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = GoalMode::Tool;
        output.detail = "reach";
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
    bool targetOrientation_(const SkillInput& input, Eigen::Quaterniond& orientation) const {
        orientation = input.targetOrientation;
        if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-6) {
            return false;
        }
        orientation.normalize();
        const Vec3d axis = orientation * params_.approachAxisInTarget;
        if (!axis.allFinite() || axis.norm() < 1e-6) {
            return false;
        }
        return true;
    }
    Vec3d reachOffset_(const Eigen::Quaterniond& orientation) const {
        const Vec3d localOffset = params_.endOffsetInTarget
            - params_.approachDistance * params_.approachAxisInTarget;
        return orientation * localOffset;
    }

    ReachSkillParams params_;
    double startTime_{0.0};
    double lastValidTime_{-1.0};
    double alignedSince_{-1.0};
    bool hasTarget_{false};
    bool hasOrientation_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
    std::string detail_;
};

} // arc