#pragma once

#include <base/iarc.h>
#include <manipulation/core/types.h>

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

    bool isFinite() const {
        return position.allFinite() && velocity.allFinite()
            && angularVelocity.allFinite() && jointPosition.allFinite()
            && jointVelocity.allFinite() && std::isfinite(gripper)
            && orientation.coeffs().allFinite();
    }
};

struct TaskTarget {
    bool valid{false};
    double stamp{0.0};
    double age{0.0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    Vec3d linearVelocity{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};

    bool isFinite() const {
        if (!std::isfinite(stamp) || !std::isfinite(age) || age < 0.0
            || !pose.translation().allFinite() || !pose.linear().allFinite()
            || !linearVelocity.allFinite() || !angularVelocity.allFinite()
        ) {
            return false;
        }
        const Mat3d rotation = pose.linear();
        return (rotation.transpose() * rotation).isApprox(Mat3d::Identity(), 1e-6) && rotation.determinant() > 0.0;
    }
    static TaskTarget fromBaseFrame(
        const TaskTarget& baseTarget,
        const Vec3d& basePosition,
        const Mat3d& baseRotation,
        const Vec3d& baseVelocityWorld,
        const Vec3d& baseAngularVelocityWorld,
        double now
    ) {
        TaskTarget target = baseTarget;
        const Vec3d lever = baseRotation * baseTarget.pose.translation();
        target.pose.translation() = basePosition + lever;
        target.pose.linear() = baseRotation * baseTarget.pose.linear();
        target.linearVelocity = baseVelocityWorld + baseAngularVelocityWorld.cross(lever) + baseRotation * baseTarget.linearVelocity;
        target.angularVelocity = baseAngularVelocityWorld + baseRotation * baseTarget.angularVelocity;
        target.age = std::max(baseTarget.age, std::max(0.0, now - baseTarget.stamp));
        return target;
    }
};

struct TaskGoal {
    Eigen::Isometry3d toolPose{Eigen::Isometry3d::Identity()};
    Vec3d toolVelocity{Vec3d::Zero()};
    Vec3d toolAngularVelocity{Vec3d::Zero()};
    Eigen::Isometry3d basePose{Eigen::Isometry3d::Identity()};
    Vec3d baseVelocity{Vec3d::Zero()};
    double baseYawRate{0.0};
};

struct GoalTolerance {
    double position{0.02};
    double rotation{0.1};
};

struct GoalSpec {
    Eigen::Isometry3d targetOffset{Eigen::Isometry3d::Identity()};
    Vec3d approachAxisInTarget{0.0, 0.0, -1.0};
    double approachOffset{0.0};
    bool lockTargetYaw{false};
    GoalTolerance alignTolerance;
    GoalTolerance approachTolerance;
};

struct TaskCommand {
    double gripper{1.0};
    bool approach{false};
    Vec3d eeOffset{Vec3d::Zero()};
    TargetLatchMode latch{TargetLatchMode::NONE};
    GoalSpec goal;
};

struct BaseAnchor {
    Vec3d position{Vec3d::Zero()};
    double yaw{0.0};
};

struct TaskTrajectory {
    std::array<Pose, kMpcHorizon + 1> toolWaypoints;
    std::array<BaseAnchor, kMpcHorizon + 1> baseAnchors;
    std::array<double, kMpcHorizon + 1> nodeTimes{};
};

struct WrenchEstimate {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d torqueBody{Vec3d::Zero()};
    bool valid{false};
};

struct MpcReference {
    Pose eePose;
    Vec3d eeVelocity{Vec3d::Zero()};
    // Soft posture prior, not a hard joint trajectory.
    Vec4d joint{Vec4d::Zero()};
    // Soft feedforward anchors for the redundant base, not tracked trajectories.
    Vec3d basePosition{Vec3d::Zero()};
    Vec3d baseVelocity{Vec3d::Zero()};
    Eigen::Quaterniond baseOrientation{1.0, 0.0, 0.0, 0.0};
    Vec3d baseAngularVelocity{Vec3d::Zero()};

    double baseYaw() const {
        return misc::rpyFromQuaternion(baseOrientation)[2];
    }
};

using MpcReferenceSequence = std::array<MpcReference, kMpcHorizon + 1>;

struct WrenchCommand {
    double gripper{0.0};
    Vec3d force{Vec3d::Zero()};
    Vec3d torque{Vec3d::Zero()};
    Vec4d joint{Vec4d::Zero()};
};

} // arc
