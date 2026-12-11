#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdef.h>

namespace arc {

constexpr int kMpcHorizon = 32;

struct UamState {
    double stamp{0.0};
    double gripper{0.0};
    Vec3d position{Vec3d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    Vec3d velocity{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
    Vec4d jointPosition{Vec4d::Zero()};
    Vec4d jointVelocity{Vec4d::Zero()};
};

struct EeState {
    Vec3d position{Vec3d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
};

struct GraspTarget {
    bool valid{false};
    int targetId{-1};
    double stamp{0.0};
    double age{0.0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Vec3d linearVelocity{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
};

struct ToolWaypoint {
    Vec3d toolPosition{Vec3d::Zero()};
    Eigen::Quaterniond toolOrientation{1.0, 0.0, 0.0, 0.0};
    Vec3d toolLinearVelocity{Vec3d::Zero()};
    Vec3d toolAngularVelocity{Vec3d::Zero()};
    GraspState phase{GraspState::IDLE};
    double time{0.0};
};

struct TaskTrajectory {
    std::array<ToolWaypoint, kMpcHorizon + 1> waypoints;
    int count{0};
};

struct MpcReference {
    Vec3d eePosition{Vec3d::Zero()};
    Vec3d eeVelocity{Vec3d::Zero()};
    Eigen::Quaterniond eeOrientation{1.0, 0.0, 0.0, 0.0};
    Vec4d joint{Vec4d::Zero()};
    Vec3d baseVelocity{Vec3d::Zero()};
    double baseYaw{0.0};
};

using MpcReferenceSequence =
    std::array<MpcReference, kMpcHorizon + 1>;

struct UamCommand {
    uint8_t mode{0};
    double gripper{0.0};
    double thrust{0.0};
    Vec3d force{Vec3d::Zero()};
    Vec3d torque{Vec3d::Zero()};
    Vec4d joint{Vec4d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    MpcBackendKind backend{MpcBackendKind::FullyAct};
};

} // arc
