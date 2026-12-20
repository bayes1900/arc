#pragma once

#include <base/iarc.h>
#include <manipulation/config/trajectory.h>
#include <manipulation/core/data.h>

namespace arc {

struct TaskTrajectoryInput {
    Pose startToolPose;
    Vec3d startToolVelocity{Vec3d::Zero()};
    Vec3d startBasePosition{Vec3d::Zero()};
    Vec3d startBaseVelocity{Vec3d::Zero()};
    double startBaseYaw{0.0};
    double startBaseYawRate{0.0};
    TaskGoal goal;
    std::array<double, kMpcHorizon + 1> nodeTimes{};
};

class PdTaskTrajectoryBuilder {
public:
    PdTaskTrajectoryBuilder(const TrajectoryConfig& params)
        : params_(params)
    {}

public:
    TaskTrajectory build(const TaskTrajectoryInput& input) const {
        TaskTrajectory trajectory;
        trajectory.nodeTimes = input.nodeTimes;

        const Eigen::Isometry3d baseStart = misc::poseFromXyzRpy(input.startBasePosition, 0.0, 0.0, input.startBaseYaw);
        const Eigen::Isometry3d toolStart = misc::poseFromXyzQuaternion(input.startToolPose.position, input.startToolPose.orientation);
        const Eigen::Isometry3d relativeStart = baseStart.inverse() * toolStart;
        const Eigen::Isometry3d relativeGoal = input.goal.basePose.inverse() * input.goal.toolPose;
        const Vec3d baseOmegaStart(0.0, 0.0, input.startBaseYawRate);
        const Vec3d relativeStartVelocity = baseStart.linear().transpose() * (input.startToolVelocity - input.startBaseVelocity - baseOmegaStart.cross(toolStart.translation() - input.startBasePosition));
        const Vec3d goalBaseOmega(0.0, 0.0, input.goal.baseYawRate);
        const Vec3d relativeGoalVelocity = input.goal.basePose.linear().transpose() * (input.goal.toolVelocity - input.goal.baseVelocity - goalBaseOmega.cross(input.goal.toolPose.translation() - input.goal.basePose.translation()));

        const Vec3d goalBasePosition = input.goal.basePose.translation();
        const Vec3d goalBaseVelocity = input.goal.baseVelocity;
        const double goalBaseYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(input.goal.basePose.linear()))[2];
        const double goalBaseYawRate = input.goal.baseYawRate;
        const double yawKp = params_.baseYawReferenceOmega * params_.baseYawReferenceOmega;
        const double yawKd = 2.0 * params_.baseYawReferenceOmega;
        const Eigen::Quaterniond initialGoalOrientation(relativeGoal.linear());
        const Vec3d relativeToolAngularVelocity = input.goal.basePose.linear().transpose() * (input.goal.toolAngularVelocity - goalBaseOmega);
        const Eigen::Quaterniond startOrientation(relativeStart.linear());

        PdState basePd{input.startBasePosition, input.startBaseVelocity, params_.baseReferenceOmega, params_.maxBaseLinearAcceleration, params_.maxBaseLinearSpeed};
        double baseYaw = input.startBaseYaw;
        double baseYawRate = input.startBaseYawRate;
        PdState relativePd{relativeStart.translation(), relativeStartVelocity, params_.referenceOmega, params_.maxLinearAcceleration, params_.maxLinearSpeed};

        for (int i = 0; i <= kMpcHorizon; ++ i) {
            const double time = input.nodeTimes[i];
            const Eigen::Quaterniond baseOrientation = misc::quaternionFromRpy(0.0, 0.0, baseYaw);
            Eigen::Quaterniond goalOrientation = initialGoalOrientation;
            if (relativeToolAngularVelocity.allFinite() && relativeToolAngularVelocity.norm() > 1e-12) {
                const Vec3d rotation = relativeToolAngularVelocity * time;
                const Eigen::Quaterniond delta(Eigen::AngleAxisd(rotation.norm(), rotation.normalized()));
                goalOrientation = (delta * initialGoalOrientation).normalized();
            }
            const Eigen::Quaterniond relativeOrientation = misc::advanceOrientation(startOrientation, goalOrientation, params_.maxAngularSpeed * time);
            trajectory.baseAnchors[i].position = basePd.position;
            trajectory.baseAnchors[i].yaw = baseYaw;
            trajectory.toolWaypoints[i].position = basePd.position + baseOrientation * relativePd.position;
            trajectory.toolWaypoints[i].orientation = (baseOrientation * relativeOrientation).normalized();
            if (i == kMpcHorizon) {
                break;
            }
            const double dtRaw = input.nodeTimes[i + 1] - time;
            const double dt = std::isfinite(dtRaw) && dtRaw > 0.0 ? dtRaw : 0.0;
            basePd.step(goalBasePosition + goalBaseVelocity * time, goalBaseVelocity, dt);
            const double goalYawAtTime = misc::wrapAngle(goalBaseYaw + goalBaseYawRate * time);
            double yawAcceleration = yawKp * misc::wrapAngle(goalYawAtTime - baseYaw) + yawKd * (goalBaseYawRate - baseYawRate);
            yawAcceleration = std::clamp(yawAcceleration, -params_.maxBaseYawAcceleration, params_.maxBaseYawAcceleration);
            baseYaw = misc::wrapAngle(baseYaw + baseYawRate * dt);
            baseYawRate += yawAcceleration * dt;
            baseYawRate = std::clamp(baseYawRate, -params_.maxBaseYawSpeed, params_.maxBaseYawSpeed);
            relativePd.step(relativeGoal.translation() + relativeGoalVelocity * time, relativeGoalVelocity, dt);
        }
        return trajectory;
    }

private:
    struct PdState {
        Vec3d position{Vec3d::Zero()};
        Vec3d velocity{Vec3d::Zero()};
        double omega{0.0};
        double maxAcceleration{0.0};
        double maxSpeed{0.0};

        void step(const Vec3d& goalPosition, const Vec3d& goalVelocity, double dt) {
            if (!(dt > 0.0) || !std::isfinite(dt)) {
                return;
            }
            const double kp = omega * omega;
            const double kd = 2.0 * omega;
            Vec3d acceleration = kp * (goalPosition - position) + kd * (goalVelocity - velocity);
            misc::clampNorm(acceleration, maxAcceleration);
            position += velocity * dt;
            velocity += acceleration * dt;
            misc::clampNorm(velocity, maxSpeed);
        }
    };

private:
    TrajectoryConfig params_;
};

} // arc
