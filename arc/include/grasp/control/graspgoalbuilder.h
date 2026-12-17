#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/mpc/eemodel.h>

namespace arc {

struct GraspGoalBuilderParams {
    Eigen::Isometry3d graspOffset{Eigen::Isometry3d::Identity()};
    double minBaseHeight{0.3};
    double preGraspOffset{0.12};
    bool lockTargetYaw{false};
    Vec4d graspReadyJoint{Vec4d::Zero()};
};

class GraspGoalBuilder {
public:
    GraspGoalBuilder(const GraspGoalBuilderParams& params, const GraspParams& grasp)
        : params_(params)
        , grasp_(grasp)
    {
        computeGraspGeometry_();
    }
    const Vec3d& toolOffsetInBase() const {
        return toolOffsetInBase_;
    }
    double toolYawInBase() const {
        return toolYawInBase_;
    }
    Eigen::Isometry3d desiredToolPose(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double nominalBaseYaw) const {
        Eigen::Isometry3d desired = target.pose * params_.graspOffset;
        if (preGrasp) {
            desired.translation() += target.pose.linear().col(2) * params_.preGraspOffset;
        }
        desired.translation() += eeOffset;
        if (params_.lockTargetYaw) {
            const double desiredYaw = nominalBaseYaw + toolYawInBase_;
            const double currentYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(desired.linear()))[2];
            desired.linear() = misc::rotationFromRpy(0.0, 0.0, misc::wrapAngle(desiredYaw - currentYaw)) * desired.linear();
        }
        return desired;
    }
    Eigen::Isometry3d desiredEePose(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double nominalBaseYaw) const {
        Eigen::Isometry3d desired = desiredToolPose(target, preGrasp, eeOffset, nominalBaseYaw);
        desired.translation() -= desired.linear() * grasp_.toolOffset;
        return desired;
    }
    double baseYawForToolPose_(const Eigen::Isometry3d& toolPose) const {
        const Vec3d approach = toolPose.linear() * Vec3d(0.0, 0.0, -1.0);
        if (hasToolApproachYaw_ && std::hypot(approach.x(), approach.y()) > 1e-3) {
            return misc::wrapAngle(std::atan2(approach.y(), approach.x()) - toolApproachYawInBase_);
        }
        const double toolYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(toolPose.linear()))[2];
        return misc::wrapAngle(toolYaw - toolYawInBase_);
    }
    bool desiredBasePose(const Eigen::Isometry3d& toolPose, Eigen::Isometry3d& basePose) const {
        const double baseYaw = baseYawForToolPose_(toolPose);
        basePose = Eigen::Isometry3d::Identity();
        basePose.linear() = misc::rotationFromRpy(0.0, 0.0, baseYaw);
        basePose.translation() = toolPose.translation() - basePose.linear() * toolOffsetInBase_;
        return basePose.translation().z() >= params_.minBaseHeight;
    }
    bool buildGoal(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double nominalBaseYaw, GraspGoal& goal) const {
        goal.toolPose = desiredToolPose(target, preGrasp, eeOffset, nominalBaseYaw);
        goal.toolVelocity = target.linearVelocity;
        if (!desiredBasePose(goal.toolPose, goal.basePose)) {
            return false;
        }
        goal.baseVelocity = target.linearVelocity + target.angularVelocity.cross(goal.basePose.translation() - target.pose.translation());
        goal.baseYawRate = params_.lockTargetYaw ? 0.0 : target.angularVelocity.z();
        return true;
    }
    bool buildToolGoal(const GraspTarget& target, const Vec3d& eeOffset, double nominalBaseYaw, GraspGoal& goal) const {
        (void)nominalBaseYaw;
        goal.toolPose = target.pose;
        goal.toolPose.translation() += eeOffset;
        if (!desiredBasePose(goal.toolPose, goal.basePose)) {
            return false;
        }
        goal.toolVelocity = target.linearVelocity;
        goal.baseVelocity = target.linearVelocity;
        goal.baseYawRate = 0.0;
        return true;
    }

private:
    void computeGraspGeometry_() {
        const UamKinematics kinematics(grasp_);
        const Eigen::Isometry3d toolInBase = kinematics.toolPoseInBase(params_.graspReadyJoint);
        toolOffsetInBase_ = toolInBase.translation();
        toolYawInBase_ = misc::rpyFromQuaternion(Eigen::Quaterniond(toolInBase.linear()))[2];
        const Vec3d approach = toolInBase.linear() * Vec3d(0.0, 0.0, -1.0);
        hasToolApproachYaw_ = std::hypot(approach.x(), approach.y()) > 1e-3;
        toolApproachYawInBase_ = hasToolApproachYaw_ ? std::atan2(approach.y(), approach.x()) : 0.0;
    }

private:
    GraspGoalBuilderParams params_;
    GraspParams grasp_;
    Vec3d toolOffsetInBase_{Vec3d::Zero()};
    double toolYawInBase_{0.0};
    bool hasToolApproachYaw_{false};
    double toolApproachYawInBase_{0.0};
};

} // arc