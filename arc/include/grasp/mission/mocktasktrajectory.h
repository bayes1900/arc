#pragma once

#include <base/misc.h>
#include <grasp/mission/tasktrajectory.h>

namespace arc {

struct MockTaskTrajectoryParams {
    double referenceOmega{5.0};
    double maxLinearSpeed{0.25};
    double maxLinearAcceleration{0.5};
    double maxAngularSpeed{0.5};
};

class MockTaskTrajectoryBuilder : public TaskTrajectoryBuilder {
public:
    explicit MockTaskTrajectoryBuilder(
        const MockTaskTrajectoryParams& params = MockTaskTrajectoryParams())
        : params_(params)
    {}

    TaskTrajectory build(
        const Vec3d& startToolPosition,
        const Eigen::Quaterniond& startToolOrientation,
        const Vec3d& startToolVelocity,
        const Eigen::Isometry3d& goalToolPose,
        const Vec3d& goalToolVelocity,
        const GraspTarget& target,
        GraspState phase,
        const std::array<double, kMpcHorizon + 1>& nodeTimes
    ) override {
        (void)target;
        TaskTrajectory trajectory;
        const Vec3d goalPosition = goalToolPose.translation();
        const Eigen::Quaterniond goalOrientation(goalToolPose.linear());
        const double kp = params_.referenceOmega * params_.referenceOmega;
        const double kd = 2.0 * params_.referenceOmega;
        Vec3d p = startToolPosition;
        Vec3d v = startToolVelocity;
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            const double dt = (i < kMpcHorizon)
                ? nodeTimes[i + 1] - nodeTimes[i] : 0.0;
            ToolWaypoint& waypoint = trajectory.waypoints[i];
            waypoint.toolPosition = p;
            waypoint.toolLinearVelocity = v;
            waypoint.toolOrientation = misc::advanceOrientation(
                startToolOrientation, goalOrientation,
                params_.maxAngularSpeed * nodeTimes[i]);
            waypoint.toolAngularVelocity.setZero();
            waypoint.phase = phase;
            waypoint.time = nodeTimes[i];

            const Vec3d predictedGoal = goalPosition + goalToolVelocity * nodeTimes[i];
            Vec3d acceleration = kp * (predictedGoal - p)
                + kd * (goalToolVelocity - v);
            misc::clampNorm(acceleration, params_.maxLinearAcceleration);
            p += v * dt;
            v += acceleration * dt;
            misc::clampNorm(v, params_.maxLinearSpeed);
        }
        trajectory.count = kMpcHorizon + 1;
        return trajectory;
    }

private:
    MockTaskTrajectoryParams params_;
};

} // arc