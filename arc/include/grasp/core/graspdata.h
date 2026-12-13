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

struct GraspGoal {
    Eigen::Isometry3d toolPose{Eigen::Isometry3d::Identity()};
    Vec3d toolVelocity{Vec3d::Zero()};
    Eigen::Isometry3d basePose{Eigen::Isometry3d::Identity()};
    Vec3d baseVelocity{Vec3d::Zero()};
    double baseYawRate{0.0};
};

struct ToolWaypoint {
    Vec3d toolPosition{Vec3d::Zero()};
    Eigen::Quaterniond toolOrientation{1.0, 0.0, 0.0, 0.0};
    GraspState phase{GraspState::IDLE};
};

struct BaseAnchor {
    Vec3d position{Vec3d::Zero()};
    double yaw{0.0};
};

struct TaskTrajectory {
    std::array<ToolWaypoint, kMpcHorizon + 1> toolWaypoints;
    std::array<BaseAnchor, kMpcHorizon + 1> baseAnchors;
    int count{0};
};

struct WrenchEstimate {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d torqueBody{Vec3d::Zero()};
    double stamp{0.0};
    bool valid{false};
};

struct MpcReference {
    Vec3d eePosition{Vec3d::Zero()};
    Vec3d eeVelocity{Vec3d::Zero()};
    Eigen::Quaterniond eeOrientation{1.0, 0.0, 0.0, 0.0};
    // Soft posture prior, not a hard joint trajectory.
    Vec4d joint{Vec4d::Zero()};
    // Soft feedforward anchors for the redundant base, not tracked trajectories.
    Vec3d basePosition{Vec3d::Zero()};
    Vec3d baseVelocity{Vec3d::Zero()};
    double baseYaw{0.0};
    double baseYawRate{0.0};
    // First-order ESDF linearisation: [distance, gradient xyz]. Defaults are free space.
    Vec4d baseEsdf{Vec4d(1e3, 0.0, 0.0, 0.0)};
    Vec4d eeEsdf{Vec4d(1e3, 0.0, 0.0, 0.0)};
    double avoidanceClearance{0.0};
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
