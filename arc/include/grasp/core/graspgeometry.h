#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdef.h>

namespace arc {

inline Eigen::Isometry3d poseFromXyzRpy(const Vec3d& xyz, double roll, double pitch, double yaw) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::AngleAxisd(yaw, Vec3d::UnitZ()).toRotationMatrix()
        * Eigen::AngleAxisd(pitch, Vec3d::UnitY()).toRotationMatrix()
        * Eigen::AngleAxisd(roll, Vec3d::UnitX()).toRotationMatrix();
    pose.translation() = xyz;
    return pose;
}

inline Eigen::Matrix3d rotationFromRpy(double roll, double pitch, double yaw) {
    return poseFromXyzRpy(Vec3d::Zero(), roll, pitch, yaw).linear();
}

inline Eigen::Quaterniond quaternionFromRpy(double roll, double pitch, double yaw) {
    Eigen::Quaterniond quaternion(rotationFromRpy(roll, pitch, yaw));
    quaternion.normalize();
    return quaternion;
}

inline Vec3d rpyFromQuaternion(const Eigen::Quaterniond& orientation) {
    const Mat3d rotation = orientation.normalized().toRotationMatrix();
    return Vec3d(
        std::atan2(rotation(2, 1), rotation(2, 2)),
        std::asin(std::max(-1.0, std::min(1.0, -rotation(2, 0)))),
        std::atan2(rotation(1, 0), rotation(0, 0)));
}

inline Eigen::Isometry3d poseFromXyzQuaternion(const Vec3d& xyz, const Eigen::Quaterniond& orientation) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = orientation.normalized().toRotationMatrix();
    pose.translation() = xyz;
    return pose;
}

inline Vec3d rotationError(const Eigen::Matrix3d& desired, const Eigen::Matrix3d& current) {
    const Eigen::AngleAxisd delta(desired * current.transpose());
    if (std::abs(delta.angle()) < 1e-12) {
        return Vec3d::Zero();
    }
    return delta.axis() * delta.angle();
}

inline double clampValue(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

} // arc
