#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <base/misc.h>

namespace arc {

class UamKinematics {
public:
    explicit UamKinematics(const GraspParams& params = GraspParams())
        : params_(params)
    {
        buildChain_();
    }
    const GraspParams& params() const {
        return params_;
    }
    const Eigen::Isometry3d& baseToArmBase() const {
        return baseToArmBase_;
    }
    const Eigen::Isometry3d& jointOrigin(int index) const {
        return jointOrigins_[index];
    }
    const Eigen::Isometry3d& j4ToEe() const {
        return j4ToEe_;
    }
    const Eigen::Isometry3d& eeToTool() const {
        return eeToTool_;
    }
    Eigen::Isometry3d armBaseToEe(const Vec4d& joint) const {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        for (int i = 0; i < 4; ++ i) {
            transform = transform * jointOrigins_[i] * rotationZ_(joint[i]);
        }
        return transform * j4ToEe_;
    }
    Eigen::Isometry3d baseToEe(const UamState& state) const {
        return misc::poseFromXyzQuaternion(state.position, state.orientation) * baseToArmBase_
            * armBaseToEe(state.jointPosition);
    }
    Eigen::Isometry3d toolPose(const Eigen::Isometry3d& ee) const {
        return ee * eeToTool_;
    }
    Eigen::Isometry3d toolPoseInBase(const Vec4d& joint) const {
        return toolPose(baseToArmBase_ * armBaseToEe(joint));
    }
    EeState forwardKinematics(const UamState& state, bool tool = false) const {
        EeState ee;
        const Eigen::Isometry3d baseToEePose = baseToEe(state);
        const Eigen::Isometry3d eePose = tool ? toolPose(baseToEePose) : baseToEePose;

        ee.position = eePose.translation();
        ee.orientation = Eigen::Quaterniond(eePose.linear());
        ee.orientation.normalize();
        return ee;
    }
    Eigen::Matrix<double, 6, 4> jacobian(const UamState& state, bool tool = false) const {
        std::array<Vec3d, 4> jointPositions;
        std::array<Vec3d, 4> jointAxes;
        Eigen::Isometry3d transform = misc::poseFromXyzQuaternion(state.position, state.orientation) * baseToArmBase_;

        for (int i = 0; i < 4; ++ i) {
            transform = transform * jointOrigins_[i];
            jointPositions[i] = transform.translation();
            jointAxes[i] = transform.linear() * Vec3d::UnitZ();
            transform = transform * rotationZ_(state.jointPosition[i]);
        }
        transform = transform * j4ToEe_;
        if (tool) {
            transform = transform * eeToTool_;
        }

        const Vec3d endEffector = transform.translation();
        Eigen::Matrix<double, 6, 4> result;
        for (int i = 0; i < 4; ++ i) {
            result.block<3, 1>(0, i) = jointAxes[i].cross(endEffector - jointPositions[i]);
            result.block<3, 1>(3, i) = jointAxes[i];
        }
        return result;
    }

private:
    static Eigen::Isometry3d rotationZ_(double angle) {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.linear() = Eigen::AngleAxisd(angle, Vec3d::UnitZ()).toRotationMatrix();
        return transform;
    }
    void buildChain_() {
        baseToArmBase_ = misc::poseFromXyzRpy(Vec3d(0.1, 0.0, -0.053), 0.0, 0.0, 0.0);
        jointOrigins_[0] = misc::poseFromXyzRpy(Vec3d(0.000601722, 0.0, -0.036), 0.0, 0.0, 0.5 * __pi__);
        jointOrigins_[1] = misc::poseFromXyzRpy(Vec3d(-0.019, 0.0, -0.0405), 0.5 * __pi__, 0.0, 0.5 * __pi__);
        jointOrigins_[2] = misc::poseFromXyzRpy(Vec3d(-0.024, -0.128, 0.038), -__pi__, 0.0, 0.5 * __pi__);
        jointOrigins_[3] = misc::poseFromXyzRpy(Vec3d(0.0, -0.124, 0.0381), -__pi__, 0.0, 0.0);
        j4ToEe_ = misc::poseFromXyzRpy(Vec3d(-0.032, 0.028, 0.008), 0.5 * __pi__, -0.5 * __pi__, 0.0);

        eeToTool_ = Eigen::Isometry3d::Identity();
        eeToTool_.translation() = params_.toolOffset;
    }

    GraspParams params_;
    Eigen::Isometry3d baseToArmBase_{Eigen::Isometry3d::Identity()};
    std::array<Eigen::Isometry3d, 4> jointOrigins_;
    Eigen::Isometry3d j4ToEe_{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d eeToTool_{Eigen::Isometry3d::Identity()};
};

} // arc
