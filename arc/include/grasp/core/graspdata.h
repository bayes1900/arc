#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdef.h>

namespace arc {

struct UamState {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double stamp{0.0};
    Vec3d position{Vec3d::Zero()};
    Vec3d velocity{Vec3d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    Vec3d angularVelocity{Vec3d::Zero()};
    Vec4d jointPosition{Vec4d::Zero()};
    Vec4d jointVelocity{Vec4d::Zero()};
    double gripper{0.0};
};

struct EeState {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double stamp{0.0};
    Vec3d position{Vec3d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    Vec3d linearVelocity{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
    double gripper{0.0};
};

struct GraspTarget {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double stamp{0.0};
    int targetId{-1};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Vec3d linearVelocity{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
    double confidence{0.0};
    double age{0.0};
    bool valid{false};
};

struct MpcReference {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vec3d eePosition{Vec3d::Zero()};
    Eigen::Quaterniond eeOrientation{1.0, 0.0, 0.0, 0.0};
    Vec4d joint{Vec4d::Zero()};
    double baseYaw{0.0};
    double gripper{0.0};
};

struct UamCommand {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vec3d force{Vec3d::Zero()};
    Vec3d torque{Vec3d::Zero()};
    Vec4d joint{Vec4d::Zero()};
    double gripper{0.0};
    uint8_t mode{0};
    double thrust{0.0};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    MpcBackendKind backend{MpcBackendKind::FullyAct};
};

} // arc
