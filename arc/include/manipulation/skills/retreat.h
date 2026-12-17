#pragma once

#include <manipulation/tasks/skill.h>

#include <algorithm>
#include <string>

namespace arc {

struct RetreatSkillParams {
    Vec3d retreatAxisInTarget{Vec3d(0.0, 0.0, -1.0)};
    double startOffset{0.02};
    double endOffset{-0.25};
    bool useLocalOffsets{false};
    Vec3d startLocalOffset{Vec3d::Zero()};
    Vec3d endLocalOffset{Vec3d::Zero()};
    double duration{1.0};
    double holdDuration{0.1};
    double gripper{1.0};
    GoalMode goalMode{GoalMode::Tool};
};

class RetreatSkill : public Skill {
public:
    explicit RetreatSkill(const RetreatSkillParams& params = RetreatSkillParams())
        : params_(params)
    {}
    const char* name() const override {
        return "retreat";
    }
    void reset(double now) override {
        startTime_ = now;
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
            return fail_(output, TaskResult::FATAL, "mpc fault");
        }
        if (input.targetValid) {
            Eigen::Quaterniond orientation;
            if (targetOrientation_(input, orientation)) {
                hasTarget_ = true;
                lastOrientation_ = orientation;
                hasOrientation_ = true;
                lastAxis_ = (orientation * params_.retreatAxisInTarget).normalized();
            }
        }
        if (hasOrientation_ && (params_.useLocalOffsets || !lastAxis_.isZero())) {
            const double elapsed = input.now - startTime_;
            output.eeOffset = offsetAt_(elapsed);
        }
        output.state = TaskState::RETREAT;
        if (input.now - startTime_ >= params_.duration + params_.holdDuration) {
            output.status = SkillStatus::DONE;
            output.result = TaskResult::SUCCESS;
            output.active = false;
            output.state = TaskState::DONE;
            output.detail = "retreat done";
        }
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::RETREAT;
        output.result = TaskResult::NONE;
        output.gripper = params_.gripper;
        output.active = true;
        output.preGrasp = false;
        output.eeOffset = Vec3d::Zero();
        output.goalMode = params_.goalMode;
        output.detail = "retreat";
        return output;
    }
    SkillOutput fail_(SkillOutput output, TaskResult result, const std::string& detail) {
        detail_ = detail;
        output.status = SkillStatus::FAILED;
        output.state = TaskState::ABORT;
        output.result = result;
        output.active = false;
        output.detail = detail;
        return output;
    }
    Vec3d offsetAt_(double elapsed) const {
        double smooth = 1.0;
        if (params_.duration > 1e-6) {
            const double fraction = std::clamp(elapsed / params_.duration, 0.0, 1.0);
            smooth = fraction * fraction * (3.0 - 2.0 * fraction);
        }
        if (params_.useLocalOffsets) {
            const Vec3d localOffset = params_.startLocalOffset
                + (params_.endLocalOffset - params_.startLocalOffset) * smooth;
            return lastOrientation_ * localOffset;
        }
        const double offset = params_.startOffset + (params_.endOffset - params_.startOffset) * smooth;
        return offset * lastAxis_;
    }
    bool targetOrientation_(const SkillInput& input, Eigen::Quaterniond& orientation) const {
        orientation = input.targetOrientation;
        if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-6) {
            return false;
        }
        orientation.normalize();
        if (!params_.useLocalOffsets) {
            const Vec3d axis = orientation * params_.retreatAxisInTarget;
            if (!axis.allFinite() || axis.norm() < 1e-6) {
                return false;
            }
        }
        return true;
    }

    RetreatSkillParams params_;
    double startTime_{0.0};
    bool hasTarget_{false};
    bool hasOrientation_{false};
    Eigen::Quaterniond lastOrientation_{1.0, 0.0, 0.0, 0.0};
    Vec3d lastAxis_{Vec3d::Zero()};
    std::string detail_;
};

} // arc