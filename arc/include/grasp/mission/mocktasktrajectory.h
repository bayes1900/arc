#pragma once

#include <base/iarc.h>
#include <base/misc.h>
#include <grasp/mission/tasktrajectory.h>

#include <algorithm>
#include <array>

namespace arc {

struct MockTaskTrajectoryParams {
    double referenceOmega{5.0};
    double maxLinearSpeed{0.25};
    double maxLinearAcceleration{0.5};
    double maxAngularSpeed{0.5};
    double baseReferenceOmega{3.0};
    double maxBaseLinearSpeed{0.25};
    double maxBaseLinearAcceleration{0.5};
    double baseYawReferenceOmega{3.0};
    double maxBaseYawSpeed{0.5};
    double maxBaseYawAcceleration{1.0};
};

class MockTaskTrajectoryBuilder : public TaskTrajectoryBuilder {
public:
    explicit MockTaskTrajectoryBuilder(
        const MockTaskTrajectoryParams& params = MockTaskTrajectoryParams()
    )
        : params_(params)
    {}

    TaskTrajectory build(const TaskTrajectoryInput& input) override {
        TaskTrajectory trajectory;
        trajectory.count = kMpcHorizon + 1;

        std::array<Vec3d, kMpcHorizon + 1> basePositions;
        std::array<double, kMpcHorizon + 1> baseYaws{};
        buildBase_(input, basePositions, baseYaws);

        const Eigen::Isometry3d baseStart = misc::poseFromXyzRpy(
            input.startBasePosition, 0.0, 0.0, input.startBaseYaw);
        const Eigen::Isometry3d toolStart = misc::poseFromXyzQuaternion(
            input.startToolPosition, input.startToolOrientation.normalized());
        const Eigen::Isometry3d relativeStart = baseStart.inverse() * toolStart;
        const Eigen::Isometry3d relativeGoal =
            input.goal.basePose.inverse() * input.goal.toolPose;
        const Vec3d baseOmegaStart(0.0, 0.0, input.startBaseYawRate);
        const Vec3d relativeStartVelocity =
            baseStart.linear().transpose() * (
                input.startToolVelocity - input.startBaseVelocity
                - baseOmegaStart.cross(
                    toolStart.translation() - input.startBasePosition));
        const Vec3d baseOmegaGoal(0.0, 0.0, input.goal.baseYawRate);
        const Vec3d relativeGoalVelocity =
            input.goal.basePose.linear().transpose() * (
                input.goal.toolVelocity - input.goal.baseVelocity
                - baseOmegaGoal.cross(
                    input.goal.toolPose.translation()
                    - input.goal.basePose.translation()));

        std::array<Vec3d, kMpcHorizon + 1> relativePositions;
        std::array<Eigen::Quaterniond, kMpcHorizon + 1> relativeOrientations;
        buildRelative_(
            input, relativeStart, relativeGoal,
            relativeStartVelocity, relativeGoalVelocity,
            relativePositions, relativeOrientations);

        for (int i = 0; i <= kMpcHorizon; ++ i) {
            const Eigen::Matrix3d baseRotation = misc::rotationFromRpy(
                0.0, 0.0, baseYaws[i]);
            const Vec3d relativeWorld = baseRotation * relativePositions[i];
            BaseAnchor& anchor = trajectory.baseAnchors[i];
            anchor.position = basePositions[i];
            anchor.yaw = baseYaws[i];
            ToolWaypoint& waypoint = trajectory.toolWaypoints[i];
            waypoint.toolPosition = basePositions[i] + relativeWorld;
            waypoint.toolOrientation = Eigen::Quaterniond(
                baseRotation * relativeOrientations[i].toRotationMatrix())
                .normalized();
            waypoint.phase = input.phase;
        }
        return trajectory;
    }

private:
    void buildBase_(
        const TaskTrajectoryInput& input,
        std::array<Vec3d, kMpcHorizon + 1>& positions,
        std::array<double, kMpcHorizon + 1>& yaws
    ) const {
        const Vec3d goalPosition = input.goal.basePose.translation();
        const Vec3d goalVelocity = input.goal.baseVelocity;
        const double goalYaw = misc::rpyFromQuaternion(
            Eigen::Quaterniond(input.goal.basePose.linear()))[2];
        const double goalYawRate = input.goal.baseYawRate;
        const double kp = params_.baseReferenceOmega
            * params_.baseReferenceOmega;
        const double kd = 2.0 * params_.baseReferenceOmega;
        const double yawKp = params_.baseYawReferenceOmega
            * params_.baseYawReferenceOmega;
        const double yawKd = 2.0 * params_.baseYawReferenceOmega;

        Vec3d position = input.startBasePosition;
        Vec3d velocity = input.startBaseVelocity;
        double yaw = input.startBaseYaw;
        double yawRate = input.startBaseYawRate;
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            positions[i] = position;
            yaws[i] = yaw;
            if (i == kMpcHorizon) {
                break;
            }
            const double time = input.nodeTimes[i];
            const double dt = input.nodeTimes[i + 1] - time;
            if (!(dt > 0.0)) {
                continue;
            }
            const Vec3d predictedGoal = goalPosition + goalVelocity * time;
            Vec3d acceleration = kp * (predictedGoal - position)
                + kd * (goalVelocity - velocity);
            misc::clampNorm(acceleration, params_.maxBaseLinearAcceleration);
            position += velocity * dt;
            velocity += acceleration * dt;
            misc::clampNorm(velocity, params_.maxBaseLinearSpeed);

            const double predictedYaw = goalYaw + goalYawRate * time;
            double yawAcceleration = yawKp
                * misc::wrapAngle(predictedYaw - yaw)
                + yawKd * (goalYawRate - yawRate);
            yawAcceleration = std::clamp(
                yawAcceleration, -params_.maxBaseYawAcceleration,
                params_.maxBaseYawAcceleration);
            yaw = misc::wrapAngle(yaw + yawRate * dt);
            yawRate += yawAcceleration * dt;
            yawRate = std::clamp(
                yawRate, -params_.maxBaseYawSpeed, params_.maxBaseYawSpeed);
        }
    }

    void buildRelative_(
        const TaskTrajectoryInput& input,
        const Eigen::Isometry3d& start,
        const Eigen::Isometry3d& goal,
        const Vec3d& startVelocity,
        const Vec3d& goalVelocity,
        std::array<Vec3d, kMpcHorizon + 1>& positions,
        std::array<Eigen::Quaterniond, kMpcHorizon + 1>& orientations
    ) const {
        const Eigen::Quaterniond startOrientation(start.linear());
        const Eigen::Quaterniond goalOrientation(goal.linear());
        const double kp = params_.referenceOmega * params_.referenceOmega;
        const double kd = 2.0 * params_.referenceOmega;

        Vec3d position = start.translation();
        Vec3d velocity = startVelocity;
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            positions[i] = position;
            orientations[i] = misc::advanceOrientation(
                startOrientation, goalOrientation,
                params_.maxAngularSpeed * input.nodeTimes[i]);
            if (i == kMpcHorizon) {
                break;
            }
            const double time = input.nodeTimes[i];
            const double dt = input.nodeTimes[i + 1] - time;
            if (!(dt > 0.0)) {
                continue;
            }
            const Vec3d predictedGoal = goal.translation()
                + goalVelocity * time;
            Vec3d acceleration = kp * (predictedGoal - position)
                + kd * (goalVelocity - velocity);
            misc::clampNorm(acceleration, params_.maxLinearAcceleration);
            position += velocity * dt;
            velocity += acceleration * dt;
            misc::clampNorm(velocity, params_.maxLinearSpeed);
        }
    }

    MockTaskTrajectoryParams params_;
};

} // arc