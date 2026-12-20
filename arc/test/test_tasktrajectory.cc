#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/control/pdtrajectory.h>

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

arc::TaskTrajectoryInput makeInput(
    const arc::Vec3d& startTool,
    const arc::Vec3d& goalTool,
    const arc::Vec3d& goalVelocity=arc::Vec3d::Zero()
) {
    arc::TaskTrajectoryInput input;
    input.startToolPose.position = startTool;
    input.startToolPose.orientation = Eigen::Quaterniond::Identity();
    input.goal.toolPose = arc::misc::poseFromXyzRpy(
        goalTool, 0.0, 0.0, 0.0);
    input.goal.toolVelocity = goalVelocity;
    input.nodeTimes = makeNodeTimes();
    return input;
}

arc::TaskTrajectory buildTrajectory(
    const arc::Vec3d& start,
    const arc::Vec3d& goal,
    const arc::Vec3d& goalVelocity=arc::Vec3d::Zero()
) {
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    return builder.build(makeInput(start, goal, goalVelocity));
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
    EXPECT_TRUE(trajectory.toolWaypoints[0].position.isApprox(start, 1e-12));
    EXPECT_NEAR(angularDistance(
        trajectory.toolWaypoints[0].orientation,
        Eigen::Quaterniond::Identity()), 0.0, 1e-12);
}

TEST(TaskTrajectoryTest, StartVelocityAffectsEarlyReference) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d::Zero(), arc::Vec3d(1.0, 0.0, 0.5));
    input.startToolVelocity = arc::Vec3d(0.2, 0.0, 0.0);
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory withVelocity = builder.build(input);
    const arc::TaskTrajectory withoutVelocity = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(1.0, 0.0, 0.5));
    EXPECT_GT(withVelocity.toolWaypoints[1].position.x(),
        withoutVelocity.toolWaypoints[1].position.x() + 1e-9);
}

TEST(TaskTrajectoryTest, GoalToolPoseIsUsed) {
    const arc::Vec3d start(0.0, 0.0, 0.0);
    const arc::Vec3d goal(1.0, 0.0, 0.0);
    const arc::TaskTrajectory trajectory = buildTrajectory(start, goal);
    const arc::Pose& last =
        trajectory.toolWaypoints[arc::kMpcHorizon];
    EXPECT_GT(last.position.x(), 0.0);
    EXPECT_LE(last.position.x(), goal.x() + 1e-9);
    EXPECT_NEAR(last.position.y(), 0.0, 1e-9);
    EXPECT_NEAR(last.position.z(), 0.0, 1e-9);
}

TEST(TaskTrajectoryTest, BaseAnchorStartsAtCurrentBase) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d(0.3, 0.0, 0.8), arc::Vec3d(0.8, 0.0, 0.8));
    input.startBasePosition = arc::Vec3d(0.1, -0.2, 1.0);
    input.startBaseYaw = 0.4;
    input.goal.basePose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.2, -0.2, 1.0), 0.0, 0.0, 0.2);
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory trajectory = builder.build(input);
    EXPECT_TRUE(trajectory.baseAnchors[0].position.isApprox(
        input.startBasePosition, 1e-12));
    EXPECT_NEAR(trajectory.baseAnchors[0].yaw, input.startBaseYaw, 1e-12);
}

TEST(TaskTrajectoryTest, BaseAnchorMovesTowardGoal) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d(0.3, 0.0, 0.8), arc::Vec3d(0.8, 0.0, 0.8));
    input.startBasePosition = arc::Vec3d(0.1, 0.0, 1.0);
    input.goal.basePose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.5, 0.0, 1.0), 0.0, 0.0, 0.0);
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory trajectory = builder.build(input);
    EXPECT_GT(trajectory.baseAnchors[arc::kMpcHorizon].position.x(),
        trajectory.baseAnchors[0].position.x());
    EXPECT_LE(trajectory.baseAnchors[arc::kMpcHorizon].position.x(),
        input.goal.basePose.translation().x() + 1e-9);
}

TEST(TaskTrajectoryTest, RespectsSpeedLimit) {
    const arc::TaskTrajectory trajectory = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(2.0, 0.0, 0.0));
    const NodeTimes times = makeNodeTimes();
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const double step = (trajectory.toolWaypoints[i + 1].position
            - trajectory.toolWaypoints[i].position).norm();
        EXPECT_LE(step, 0.25 * dt + 1e-9);
    }
}

TEST(TaskTrajectoryTest, RespectsAccelerationLimit) {
    const arc::TaskTrajectory trajectory = buildTrajectory(
        arc::Vec3d::Zero(), arc::Vec3d(2.0, 0.0, 0.0));
    const NodeTimes times = makeNodeTimes();
    for (int i = 1; i < arc::kMpcHorizon; ++ i) {
        const double dtPrevious = times[i] - times[i - 1];
        const double dtNext = times[i + 1] - times[i];
        const arc::Vec3d previousVelocity =
            (trajectory.toolWaypoints[i].position
                - trajectory.toolWaypoints[i - 1].position) / dtPrevious;
        const arc::Vec3d nextVelocity =
            (trajectory.toolWaypoints[i + 1].position
                - trajectory.toolWaypoints[i].position) / dtNext;
        const double dt = 0.5 * (dtPrevious + dtNext);
        EXPECT_LE((nextVelocity - previousVelocity).norm(),
            0.5 * dt + 1e-6);
    }
}

TEST(TaskTrajectoryTest, PredictsMovingTarget) {
    const arc::Vec3d start = arc::Vec3d::Zero();
    const arc::Vec3d goal(0.01, 0.0, 0.0);
    const arc::TaskTrajectory stationary = buildTrajectory(start, goal);
    const arc::TaskTrajectory moving = buildTrajectory(
        start, goal, arc::Vec3d(0.2, 0.0, 0.0));
    EXPECT_GT(moving.toolWaypoints[2].position.x(),
        stationary.toolWaypoints[2].position.x() + 1e-6);
    EXPECT_GT(moving.toolWaypoints[arc::kMpcHorizon].position.x(),
        stationary.toolWaypoints[arc::kMpcHorizon].position.x() + 1e-3);
}

TEST(TaskTrajectoryTest, OrientationRespectsAngularLimit) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d::Zero(), arc::Vec3d(0.7, 0.0, 0.5));
    input.goal.toolPose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.7, 0.0, 0.5), 0.0, 0.0, 1.5);
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory trajectory = builder.build(input);
    const NodeTimes times = makeNodeTimes();
    for (int i = 0; i < arc::kMpcHorizon; ++ i) {
        const double dt = times[i + 1] - times[i];
        const double angle = angularDistance(
            trajectory.toolWaypoints[i].orientation,
            trajectory.toolWaypoints[i + 1].orientation);
        EXPECT_LE(angle, 0.5 * dt + 1e-9);
    }
}

TEST(TaskTrajectoryTest, GoalIsNotForcedAtLastPoint) {
    const arc::Vec3d start = arc::Vec3d::Zero();
    const arc::Vec3d goal(2.0, 0.0, 0.0);
    const arc::TaskTrajectory trajectory = buildTrajectory(start, goal);
    const arc::Vec3d last =
        trajectory.toolWaypoints[arc::kMpcHorizon].position;
    EXPECT_LT((last - goal).norm(), (start - goal).norm());
    EXPECT_GT((last - goal).norm(), 0.1);
    EXPECT_GT(last.x(), start.x());
}

TEST(TaskTrajectoryTest, RotatingBaseAndToolKeepRelativeOrientation) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d(0.2, 0.0, 0.8), arc::Vec3d(0.2, 0.0, 0.8));
    input.startBasePosition = arc::Vec3d(0.0, 0.0, 1.0);
    input.goal.basePose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.0, 0.0, 1.0), 0.0, 0.0, 0.0);
    input.goal.toolPose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.2, 0.0, 0.8), 0.0, 0.0, 0.0);
    input.goal.toolAngularVelocity = arc::Vec3d(0.0, 0.0, 1.0);
    input.goal.baseYawRate = 1.0;
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory trajectory = builder.build(input);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const Eigen::Quaterniond baseOrientation = arc::misc::quaternionFromRpy(
            0.0, 0.0, trajectory.baseAnchors[i].yaw);
        EXPECT_NEAR(angularDistance(
            trajectory.toolWaypoints[i].orientation,
            baseOrientation), 0.0, 1e-9);
    }
}

TEST(TaskTrajectoryTest, StationaryGoalWithLockedYawKeepsOrientation) {
    arc::TaskTrajectoryInput input = makeInput(
        arc::Vec3d(0.2, 0.0, 0.8), arc::Vec3d(0.2, 0.0, 0.8));
    input.startToolPose.orientation = arc::misc::quaternionFromRpy(0.0, 0.0, 0.4);
    input.goal.toolPose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.2, 0.0, 0.8), 0.0, 0.0, 0.4);
    input.goal.basePose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.0, 0.0, 1.0), 0.0, 0.0, 0.0);
    arc::TrajectoryConfig defaults;
    arc::PdTaskTrajectoryBuilder builder(defaults);
    const arc::TaskTrajectory trajectory = builder.build(input);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_NEAR(angularDistance(trajectory.toolWaypoints[i].orientation,
            trajectory.toolWaypoints[0].orientation), 0.0, 1e-9);
    }
}

} // namespace