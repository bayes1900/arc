#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>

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

    Eigen::Isometry3d armBaseToEe(const Vec4d& joint) const {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        for (int i = 0; i < 4; ++ i) {
            transform = transform * jointOrigins_[i] * rotationZ_(joint[i]);
        }
        return transform * j4ToEe_;
    }

    Eigen::Isometry3d baseToEe(const UamState& state) const {
        return poseFromXyzQuaternion(state.position, state.orientation)
            * baseToArmBase_
            * armBaseToEe(state.jointPosition);
    }

    Eigen::Isometry3d toolPose(const Eigen::Isometry3d& ee) const {
        return ee * eeToTool_;
    }

    EeState forwardKinematics(const UamState& state, bool tool = false) const {
        EeState ee;
        ee.stamp = state.stamp;
        ee.gripper = state.gripper;

        const Eigen::Matrix<double, 6, 4> jointJacobian = jacobian(state, tool);
        const Eigen::Isometry3d baseToEePose = baseToEe(state);
        const Eigen::Isometry3d eePose = tool ? toolPose(baseToEePose) : baseToEePose;

        ee.position = eePose.translation();
        ee.orientation = Eigen::Quaterniond(eePose.linear());
        ee.orientation.normalize();
        ee.linearVelocity = state.velocity
            + state.angularVelocity.cross(ee.position - state.position)
            + jointJacobian.topLeftCorner<3, 4>() * state.jointVelocity;
        ee.angularVelocity = state.angularVelocity
            + jointJacobian.bottomLeftCorner<3, 4>() * state.jointVelocity;
        return ee;
    }

    bool inverseKinematics(const Eigen::Isometry3d& basePose, const Eigen::Isometry3d& desired, Vec4d& joint, int iterations = 50) const {
        UamState state;
        state.position = basePose.translation();
        state.orientation = Eigen::Quaterniond(basePose.linear()).normalized();
        state.jointPosition = clampJoint(joint);
        const Vec4d seedJoint = state.jointPosition;
        const EeState seedEe = forwardKinematics(state, false);
        const double seedError = poseError_(desired, seedEe);
        if (seedError < 0.01) {
            joint = state.jointPosition;
            return true;
        }
        Vec4d bestJoint = state.jointPosition;
        double bestError = seedError;
        for (int iteration = 0; iteration < iterations; ++ iteration) {
            const EeState ee = forwardKinematics(state, false);
            const Vec3d positionError = desired.translation() - ee.position;
            const Vec3d orientationError = rotationError(
                desired.linear(), ee.orientation.toRotationMatrix());
            if (positionError.norm() < 1e-4 && orientationError.norm() < 1e-4) {
                break;
            }
            Eigen::Matrix<double, 6, 1> error;
            error.head<3>() = positionError;
            error.tail<3>() = orientationError;
            const Eigen::Matrix<double, 6, 4> jointJacobian = jacobian(state, false);
            Eigen::Matrix4d normal = jointJacobian.transpose() * jointJacobian;
            normal.diagonal().array() += 1e-2;
            Vec4d delta = normal.ldlt().solve(
                jointJacobian.transpose() * error
                - 0.5 * (state.jointPosition - seedJoint));
            delta = delta.cwiseMax(Vec4d::Constant(-0.1)).cwiseMin(Vec4d::Constant(0.1));
            state.jointPosition = clampJoint(state.jointPosition + delta);
            if ((state.jointPosition - seedJoint).norm() > 1.8) {
                break;
            }
            const double currentError = poseError_(desired, forwardKinematics(state, false));
            if (currentError < bestError) {
                bestError = currentError;
                bestJoint = state.jointPosition;
            }
        }
        joint = bestJoint;
        return bestError < 0.1;
    }

    Eigen::Matrix<double, 6, 4> jacobian(const UamState& state, bool tool = false) const {
        std::array<Vec3d, 4> jointPositions;
        std::array<Vec3d, 4> jointAxes;
        Eigen::Isometry3d transform = poseFromXyzQuaternion(state.position, state.orientation) * baseToArmBase_;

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

    bool jointLimitsValid(const Vec4d& joint) const {
        return (joint.array() >= params_.jointMin.array()).all()
            && (joint.array() <= params_.jointMax.array()).all();
    }

    Vec4d clampJoint(const Vec4d& joint) const {
        return joint.cwiseMax(params_.jointMin).cwiseMin(params_.jointMax);
    }

    bool withinWorkspace(const UamState& state) const {
        if (!jointLimitsValid(state.jointPosition)) {
            return false;
        }
        const double reach = armBaseToEe(state.jointPosition).translation().norm();
        return reach >= params_.minReach && reach <= params_.maxReach;
    }

private:
    double poseError_(const Eigen::Isometry3d& desired, const EeState& current) const {
        const double positionError = (desired.translation() - current.position).norm();
        const double orientationError = rotationError(
            desired.linear(), current.orientation.toRotationMatrix()).norm();
        return positionError + 0.2 * orientationError;
    }

    static Eigen::Isometry3d rotationZ_(double angle) {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.linear() = Eigen::AngleAxisd(angle, Vec3d::UnitZ()).toRotationMatrix();
        return transform;
    }

    void buildChain_() {
        baseToArmBase_ = poseFromXyzRpy(Vec3d(0.1, 0.0, -0.053), 0.0, 0.0, 0.0);
        jointOrigins_[0] = poseFromXyzRpy(
            Vec3d(0.000601722, 0.0, -0.036), 0.0, 0.0, 0.5 * GRASP_PI);
        jointOrigins_[1] = poseFromXyzRpy(
            Vec3d(-0.019, 0.0, -0.0405), 0.5 * GRASP_PI, 0.0, 0.5 * GRASP_PI);
        jointOrigins_[2] = poseFromXyzRpy(
            Vec3d(-0.024, -0.128, 0.038), -GRASP_PI, 0.0, 0.5 * GRASP_PI);
        jointOrigins_[3] = poseFromXyzRpy(
            Vec3d(0.0, -0.124, 0.0381), -GRASP_PI, 0.0, 0.0);
        j4ToEe_ = poseFromXyzRpy(
            Vec3d(-0.032, 0.028, 0.008), 0.5 * GRASP_PI, -0.5 * GRASP_PI, 0.0);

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
