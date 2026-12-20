#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>

namespace arc {

class GoalBuilder {
public:
    GoalBuilder(const RobotModel& model, const Vec4d& homeJoint, double minBaseHeight)
        : minBaseHeight_(minBaseHeight)
    {
        if (!homeJoint.allFinite()
            || (homeJoint.array() < model.jointMin().array()).any()
            || (homeJoint.array() > model.jointMax().array()).any()) {
            throw std::invalid_argument("home_joint outside URDF limits");
        }
        const Eigen::Isometry3d toolInBase = model.baseToTool(homeJoint);
        toolOffsetInBase_ = toolInBase.translation();
        toolYawInBase_ = misc::rpyFromQuaternion(Eigen::Quaterniond(toolInBase.linear()))[2];
    }
    const Vec3d& toolOffsetInBase() const {
        return toolOffsetInBase_;
    }
    double toolYawInBase() const {
        return toolYawInBase_;
    }
    Eigen::Isometry3d desiredToolPose(const TaskTarget& target, const TaskCommand& task, double nominalBaseYaw) const {
        const GoalSpec& spec = task.goal;
        Eigen::Isometry3d desired = target.pose * spec.targetOffset;
        if (task.approach && spec.approachOffset != 0.0) {
            const Vec3d axis = spec.approachAxisInTarget.norm() > 1e-6
                ? Vec3d(spec.approachAxisInTarget.normalized())
                : Vec3d(0.0, 0.0, -1.0);
            desired.translation() -= target.pose.linear() * axis * spec.approachOffset;
        }
        desired.translation() += task.eeOffset;
        if (spec.lockTargetYaw) {
            const double desiredYaw = nominalBaseYaw + toolYawInBase_;
            const double currentYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(desired.linear()))[2];
            desired.linear() = misc::rotationFromRpy(0.0, 0.0, misc::wrapAngle(desiredYaw - currentYaw)) * desired.linear();
        }
        return desired;
    }
    bool buildGoal(const TaskTarget& target, const TaskCommand& task, double nominalBaseYaw, TaskGoal& goal) const {
        if (!target.isFinite() || !task.eeOffset.allFinite()
            || !task.goal.targetOffset.matrix().allFinite()
            || !task.goal.approachAxisInTarget.allFinite()
            || !std::isfinite(nominalBaseYaw)) {
            return false;
        }
        TaskGoal candidate;
        candidate.toolPose = desiredToolPose(target, task, nominalBaseYaw);
        if (!candidate.toolPose.matrix().allFinite()
            || !desiredBasePose_(candidate.toolPose, candidate.basePose)) {
            return false;
        }
        const Vec3d toolLever = candidate.toolPose.translation() - target.pose.translation();
        candidate.toolVelocity = target.linearVelocity + target.angularVelocity.cross(toolLever);
        if (!task.goal.lockTargetYaw) {
            candidate.toolAngularVelocity = target.angularVelocity;
        } else {
            const double speed = target.angularVelocity.norm();
            candidate.toolAngularVelocity.setZero();
            if (speed > 1e-12) {
                TaskTarget perturbed = target;
                const double angle = 1e-6;
                const Eigen::AngleAxisd delta(angle, target.angularVelocity / speed);
                perturbed.pose.linear() = delta.toRotationMatrix() * target.pose.linear();
                const Eigen::Isometry3d perturbedGoal =
                    desiredToolPose(perturbed, task, nominalBaseYaw);
                candidate.toolAngularVelocity = misc::rotationError(
                    perturbedGoal.linear(), candidate.toolPose.linear()) * (speed / angle);
            }
        }
        const double baseYawRate = task.goal.lockTargetYaw ? 0.0 : target.angularVelocity.z();
        const Vec3d baseLever = candidate.toolPose.translation() - candidate.basePose.translation();
        candidate.baseYawRate = baseYawRate;
        candidate.baseVelocity = candidate.toolVelocity - Vec3d(0.0, 0.0, baseYawRate).cross(baseLever);
        if (!candidate.toolVelocity.allFinite() || !candidate.toolAngularVelocity.allFinite()
            || !candidate.baseVelocity.allFinite() || !candidate.basePose.matrix().allFinite()) {
            return false;
        }
        goal = candidate;
        return true;
    }

private:
    double baseYawForToolPose_(const Eigen::Isometry3d& toolPose) const {
        const double toolYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(toolPose.linear()))[2];
        return misc::wrapAngle(toolYaw - toolYawInBase_);
    }
    bool desiredBasePose_(const Eigen::Isometry3d& toolPose, Eigen::Isometry3d& basePose) const {
        const double baseYaw = baseYawForToolPose_(toolPose);
        const Mat3d baseRotation = misc::rotationFromRpy(0.0, 0.0, baseYaw);
        const Vec3d basePosition = toolPose.translation() - baseRotation * toolOffsetInBase_;
        if (basePosition.z() < minBaseHeight_) {
            return false;
        }
        basePose = misc::poseFromXyzRpy(basePosition, 0.0, 0.0, baseYaw);
        return true;
    }
private:
    double minBaseHeight_;
    Vec3d toolOffsetInBase_{Vec3d::Zero()};
    double toolYawInBase_{0.0};
};

} // arc
