#include <gtest/gtest.h>

#include <grasp/mission/mocktasktrajectory.h>

#include <cmath>

namespace {

using NodeTimes = std::array<double, arc::kMpcHorizon + 1>;

NodeTimes makeNodeTimes() {
    NodeTimes times{};
    const double firstStep = 0.01;
    const double remaining = (0.64 - firstStep) / (arc::kMpcHorizon - 1);
    times[0] = 0.0;
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        times[i + 1] = times[i] + (i == 0 ? firstStep : remaining);
    }
    return times;
}

arc::GraspTarget makeTarget(const arc::Vec3d& position) {
    arc::GraspTarget target;
    target.pose.translation() = position;
    target.valid = true;
    return target;
}

arc::TaskTrajectory buildTrajectory(
    const arc::Vec3d& start,
    const arc::Vec3d& goal,
    const arc::Vec3d& goalVelocity = arc::Vec3d::Zero()
) {
    arc::MockTaskTrajectoryBuilder builder;
    const NodeTimes times = makeNodeTimes();
    return builder.build(
        start,
        Eigen::Quaterniond::Identity(),
        arc::Vec3d::Zero(),
        arc::misc::poseFromXyzRpy(goal, 0.0, 0.0, 0.0),
        goalVelocity,
        makeTarget(goal),
        arc::GraspState::IDLE,
        times);
}

double angularDistance(
    const Eigen::Quaterniond& first,
    const Eigen::Quaterniond& second
) {
    Eigen::Quaterniond error = first.normalized().conjugate() * second.normalized();
    if (error.w() < 0.0) {
        error.coeffs() *= -1.0;
    }
    return 2.0 * std::acos(std::max(-1.0, std::min(1.0, error.w())));
}

TEST(TaskTrajectoryTest, StartsAtCurrentTool) {
    const arc::Vec3d start(0.1, -0.2, 0.3);
    const arc::TaskTrajectory trajectory = buildTrajectory(
        start, arc::Vec3d(1.0, 0.0, 0.5));
    EXPECT_TRUE(trajectory.waypoints[0].toolPosition.isApprox(start, 1e-12));
    EXPECT_NEAR(angularDistance(
        trajectory.waypoints[0].toolOrientation,
        Eigen::Quaterniond::Identity()), 0.0, 1e-12);
}

TEST(TaskTrajectoryTest, CountMatchesHorizon) {
    const arc::TaskTrajectory trajectory = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(1.0, 0.0, 0.5));
    EXPECT_EQ(trajectory.count, arc::kMpcHorizon + 1);
}

TEST(TaskTrajectoryTest, GoalToolPoseIsUsed) {
    const arc::Vec3d start(0.0, 0.0, 0.0);
    const arc::Vec3d goal(1.0, 0.0, 0.0);
    const arc::TaskTrajectory trajectory = buildTrajectory(start, goal);
    EXPECT_GT(trajectory.waypoints[arc::kMpcHorizon].toolPosition.x(), 0.0);
    EXPECT_LE(trajectory.waypoints[arc::kMpcHorizon].toolPosition.x(), goal.x() + 1e-9);
    EXPECT_NEAR(trajectory.waypoints[arc::kMpcHorizon].toolPosition.y(), 0.0, 1e-9);
    EXPECT_NEAR(trajectory.waypoints[arc::kMpcHorizon].toolPosition.z(), 0.0, 1e-9);
}

TEST(TaskTrajectoryTest, RespectsSpeedLimit) {
    arc::MockTaskTrajectoryBuilder builder;
    const NodeTimes times = makeNodeTimes();
    const arc::TaskTrajectory trajectory = builder.build(
        arc::Vec3d::Zero(),
        Eigen::Quaterniond::Identity(),
        arc::Vec3d::Zero(),
        arc::misc::poseFromXyzRpy(arc::Vec3d(2.0, 0.0, 0.0), 0.0, 0.0, 0.0),
        arc::Vec3d::Zero(),
        makeTarget(arc::Vec3d(2.0, 0.0, 0.0)),
        arc::GraspState::IDLE,
        times);
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const double step = (trajectory.waypoints[i + 1].toolPosition
            - trajectory.waypoints[i].toolPosition).norm();
        EXPECT_LE(step, 0.25 * dt + 1e-9);
    }
}

TEST(TaskTrajectoryTest, RespectsAccelerationLimit) {
    const arc::TaskTrajectory trajectory = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(2.0, 0.0, 0.0));
    const NodeTimes times = makeNodeTimes();
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const double delta = (trajectory.waypoints[i + 1].toolLinearVelocity
            - trajectory.waypoints[i].toolLinearVelocity).norm();
        EXPECT_LE(delta, 0.5 * dt + 1e-9);
    }
}

TEST(TaskTrajectoryTest, VelocityMatchesFiniteDifference) {
    const arc::TaskTrajectory trajectory = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(2.0, 0.0, 0.0));
    const NodeTimes times = makeNodeTimes();
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const arc::Vec3d finiteDifference =
            (trajectory.waypoints[i + 1].toolPosition
                - trajectory.waypoints[i].toolPosition) / dt;
        EXPECT_LT((trajectory.waypoints[i].toolLinearVelocity
            - finiteDifference).norm(), 1e-2);
    }
}

TEST(TaskTrajectoryTest, PredictsMovingTarget) {
    const arc::Vec3d start = arc::Vec3d::Zero();
    const arc::Vec3d goal(0.01, 0.0, 0.0);
    const arc::TaskTrajectory stationary = buildTrajectory(start, goal);
    const arc::TaskTrajectory moving = buildTrajectory(
        start, goal, arc::Vec3d(0.2, 0.0, 0.0));
    EXPECT_GT(moving.waypoints[1].toolLinearVelocity.x(),
        stationary.waypoints[1].toolLinearVelocity.x() + 1e-6);
    EXPECT_GT(moving.waypoints[arc::kMpcHorizon].toolPosition.x(),
        stationary.waypoints[arc::kMpcHorizon].toolPosition.x() + 1e-3);
    EXPECT_GT(moving.waypoints[arc::kMpcHorizon].toolLinearVelocity.x(), 0.15);
}

TEST(TaskTrajectoryTest, OrientationRespectsAngularLimit) {
    arc::MockTaskTrajectoryBuilder builder;
    const NodeTimes times = makeNodeTimes();
    arc::GraspTarget target = makeTarget(arc::Vec3d(0.7, 0.0, 0.5));
    const arc::TaskTrajectory trajectory = builder.build(
        arc::Vec3d::Zero(),
        Eigen::Quaterniond::Identity(),
        arc::Vec3d::Zero(),
        arc::misc::poseFromXyzRpy(
            arc::Vec3d(0.7, 0.0, 0.5), 0.0, 0.0, 1.5),
        arc::Vec3d::Zero(),
        target,
        arc::GraspState::IDLE,
        times);
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const double angle = angularDistance(
            trajectory.waypoints[i].toolOrientation,
            trajectory.waypoints[i + 1].toolOrientation);
        EXPECT_LE(angle, 0.5 * dt + 1e-9);
    }
}

TEST(TaskTrajectoryTest, GoalIsNotForcedAtLastPoint) {
    const arc::Vec3d start = arc::Vec3d::Zero();
    const arc::Vec3d goal(2.0, 0.0, 0.0);
    const arc::TaskTrajectory trajectory = buildTrajectory(start, goal);
    const arc::Vec3d last = trajectory.waypoints[arc::kMpcHorizon].toolPosition;
    EXPECT_LT((last - goal).norm(), (start - goal).norm());
    EXPECT_GT((last - goal).norm(), 0.1);
    EXPECT_GT(last.x(), start.x());
}

} // namespace