#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>

namespace arc {

class ArmDynamics {
private:
    struct KinematicsSnapshot {
        std::array<Vec3d, 4> jointPositions;
        std::array<Vec3d, 4> jointAxes;
        std::array<Vec3d, 4> linkCenters;
        std::array<Eigen::Matrix<double, 3, 4>, 4> linkJacobians;
        std::array<Eigen::Matrix<double, 3, 4>, 4> linkAngularJacobians;
        std::array<Eigen::Matrix3d, 4> linkInertias;
        Vec3d payloadCenter{Vec3d::Zero()};
    };

public:
    ArmDynamics(const RobotModel& model) : model_(model) {
        links_ = model_.armLinkInertias();
    }

public:
    void setPayload(double mass) {
        payloadMass_ = std::isfinite(mass) ? std::max(0.0, mass) : 0.0;
    }
    void clearPayload() {
        setPayload(0.0);
    }
    Vec6d reactionWrench(const Vec4d& joint, const Vec4d& jointVelocity, const Vec4d& jointAcceleration, const Vec3d& gravityBase) const {
        const bool hasPayload = payloadMass_ > 1e-9;
        const KinematicsSnapshot center = snapshot_(joint, hasPayload);
        const double speed = jointVelocity.norm();
        const double step = 1e-4;
        const bool moving = speed > 1e-12;
        std::array<KinematicsSnapshot, 2> buffers;
        const KinematicsSnapshot* plus = &center;
        const KinematicsSnapshot* minus = &center;
        if (moving) {
            const Vec4d delta = (step / speed) * jointVelocity;
            buffers[0] = snapshot_(joint + delta, hasPayload);
            buffers[1] = snapshot_(joint - delta, hasPayload);
            plus = &buffers[0];
            minus = &buffers[1];
        }
        const double rateScale = moving ? speed / (2.0 * step) : 0.0;
        Vec6d wrench = Vec6d::Zero();
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            const ArmLinkInertia& link = links_[index];
            const Eigen::Matrix<double, 3, 4> jacobianRate = (plus->linkJacobians[index] - minus->linkJacobians[index]) * rateScale;
            const Eigen::Matrix<double, 3, 4> angularRate = (plus->linkAngularJacobians[index] - minus->linkAngularJacobians[index]) * rateScale;
            const Vec3d acceleration = center.linkJacobians[index] * jointAcceleration + jacobianRate * jointVelocity;
            const Vec3d force = link.mass * (acceleration - gravityBase);
            const Vec3d angularVelocity = center.linkAngularJacobians[index] * jointVelocity;
            const Vec3d angularAcceleration = center.linkAngularJacobians[index] * jointAcceleration + angularRate * jointVelocity;
            const Eigen::Matrix3d inertia = center.linkInertias[index];
            const Vec3d inertiaTorque = inertia * angularAcceleration + angularVelocity.cross(inertia * angularVelocity);
            wrench.head<3>() -= force;
            wrench.tail<3>() -= center.linkCenters[index].cross(force) + inertiaTorque;
        }
        if (hasPayload) {
            const Eigen::Matrix<double, 3, 4> jacobianRate = (payloadJacobian_(plus->payloadCenter, *plus) - payloadJacobian_(minus->payloadCenter, *minus)) * rateScale;
            const Vec3d acceleration = payloadJacobian_(center.payloadCenter, center) * jointAcceleration + jacobianRate * jointVelocity;
            const Vec3d force = payloadMass_ * (acceleration - gravityBase);
            wrench.head<3>() -= force;
            wrench.tail<3>() -= center.payloadCenter.cross(force);
        }
        return wrench;
    }

private:
    KinematicsSnapshot snapshot_(const Vec4d& joint, bool includePayload) const {
        const ArmKinematics kinematics = model_.armKinematics(joint);
        KinematicsSnapshot snapshot;
        snapshot.jointPositions = kinematics.jointPositions;
        snapshot.jointAxes = kinematics.jointAxes;
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            const ArmLinkInertia& link = links_[index];
            const Eigen::Isometry3d& linkPose = kinematics.linkPoses[index];
            snapshot.linkCenters[index] = linkPose * link.com;
            snapshot.linkInertias[index] = linkPose.linear() * link.inertia * linkPose.linear().transpose();
            snapshot.linkJacobians[index].setZero();
            snapshot.linkAngularJacobians[index].setZero();
            for (int j = 0; j <= i; ++ j) {
                const size_t jointIndex = static_cast<size_t>(j);
                snapshot.linkJacobians[index].col(j) = kinematics.jointAxes[jointIndex].cross(snapshot.linkCenters[index] - kinematics.jointPositions[jointIndex]);
                snapshot.linkAngularJacobians[index].col(j) = kinematics.jointAxes[jointIndex];
            }
        }
        if (includePayload) {
            snapshot.payloadCenter = kinematics.toolPose.translation();
        }
        return snapshot;
    }
    Eigen::Matrix<double, 3, 4> payloadJacobian_(const Vec3d& center, const KinematicsSnapshot& snapshot) const {
        Eigen::Matrix<double, 3, 4> jacobian;
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            jacobian.col(i) = snapshot.jointAxes[index].cross(center - snapshot.jointPositions[index]);
        }
        return jacobian;
    }

private:
    const RobotModel& model_;
    std::array<ArmLinkInertia, 4> links_{};
    double payloadMass_{0.0};
};

} // arc
