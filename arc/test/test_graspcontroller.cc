#include <gtest/gtest.h>

#include <limits>

#include <grasp/control/graspcontroller.h>

namespace {

arc::UamState makeState() {
    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    return state;
}

arc::GraspTarget makeTarget(
    const arc::Vec3d& position,
    double yaw = 0.0
) {
    arc::GraspTarget target;
    target.valid = true;
    target.stamp = 0.0;
    target.age = 0.0;
    target.pose = arc::misc::poseFromXyzRpy(position, 0.0, 0.0, yaw);
    return target;
}

class VerticalWallField : public arc::ObstacleField {
public:
    bool ready() const override {
        return true;
    }

    bool query(const arc::Vec3d& position, arc::Vec4d& linearization) const override {
        linearization = arc::Vec4d(
            position.y() + 0.1, 0.0, 1.0, 0.0);
        return true;
    }
};

double wrappedDistance(double first, double second) {
    return std::abs(arc::misc::wrapAngle(first - second));
}

TEST(GraspControllerTest, HoverWhenTargetIsAtEe) {
    arc::UamState state = makeState();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);

    arc::GraspTarget target;
    target.stamp = 0.0;
    target.age = 0.0;
    target.valid = true;
    target.pose = arc::misc::poseFromXyzQuaternion(
        ee.position + ee.orientation * kinematics.params().toolOffset,
        ee.orientation);

    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = state.jointPosition;

    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    for (int i = 0; i < 20; ++ i) {
        controller.update(
            state, 0.01 + 0.02 * i, 0.02, 1.0, false,
            arc::Vec3d::Zero(), arc::GraspState::IDLE, command);
    }
    ASSERT_TRUE(controller.update(
        state, 0.41, 0.02, 1.0, false,
        arc::Vec3d::Zero(), arc::GraspState::IDLE, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 3.0);
}

TEST(GraspControllerTest, ToolConvergedUsesTargetPoseAndOffset) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    arc::UamState state = makeState();
    const arc::EeState tool = controller.kinematics().forwardKinematics(state, true);
    arc::GraspTarget target;
    target.valid = true;
    target.pose = Eigen::Isometry3d::Identity();
    target.pose.linear() = tool.orientation.toRotationMatrix();
    target.pose.translation() = tool.position;

    EXPECT_TRUE(controller.converged(
        state, target, false, arc::GoalMode::Tool, arc::Vec3d::Zero()));
    const arc::Vec3d offset(0.05, 0.0, 0.0);
    EXPECT_FALSE(controller.converged(
        state, target, false, arc::GoalMode::Tool, offset));
    target.pose.translation() = tool.position - offset;
    EXPECT_TRUE(controller.converged(
        state, target, false, arc::GoalMode::Tool, offset));
}

TEST(GraspControllerTest, HoverWithoutTarget) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    arc::UamCommand command;
    EXPECT_FALSE(controller.update(state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-9);
}

TEST(GraspControllerTest, HoverCorrectsAltitudeError) {
    arc::GraspControllerConfig config;
    config.mass = 4.3;
    arc::GraspController controller(config);

    arc::UamState state = makeState();

    arc::UamCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);

    state.position.z() = 0.9;
    state.velocity.z() = -0.2;
    EXPECT_FALSE(controller.update(
        state, 0.01, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_GT(command.force.z(), 4.3 * 9.81);
}

TEST(GraspControllerTest, InvalidStateFallsBackToFiniteHover) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);

    arc::UamState state;
    state.position = arc::Vec3d(
        std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
    state.velocity.z() = -0.1;
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::UamCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.y(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);
}

TEST(GraspControllerTest, FarTargetFirstUpdateDoesNotJump) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(2.0, 0.0, 1.0)), 0.0);

    arc::UamCommand command;
    for (int i = 0; i < 5; ++ i) {
        ASSERT_TRUE(controller.update(
            state, 0.01 + 0.01 * i, 0.01, 1.0, false,
            arc::Vec3d::Zero(), arc::GraspState::IDLE, command));
        EXPECT_TRUE(command.force.allFinite());
        EXPECT_TRUE(command.joint.allFinite());
        EXPECT_TRUE(controller.lastSequence()[0].basePosition.isApprox(
            state.position, 1e-9));
        EXPECT_NEAR(controller.lastSequence()[0].baseYaw, 0.0, 1e-9);
    }
}

TEST(GraspControllerTest, BasePositionPlansTowardTarget) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(2.0, 0.0, 1.0)), 0.0);

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.01, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_TRUE(sequence[0].basePosition.isApprox(state.position, 1e-9));
    EXPECT_GT(sequence[arc::kMpcHorizon].basePosition.x(), state.position.x());
    EXPECT_LE(
        (sequence[1].basePosition - sequence[0].basePosition).norm(),
        0.25 * 0.02 + 1e-9);
}

TEST(GraspControllerTest, BaseYawPlansTowardTarget) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    config.lockTargetYaw = false;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, 0.0, 0.743), 0.6);
    controller.setTarget(target, 0.0);

    const Eigen::Isometry3d goalTool =
        controller.goalBuilder().desiredToolPose(
            target, false, arc::Vec3d::Zero(), 0.0);
    const double goalYaw = arc::misc::wrapAngle(
        arc::misc::rpyFromQuaternion(Eigen::Quaterniond(goalTool.linear()))[2]
        - controller.goalBuilder().toolYawInBase());

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_NEAR(sequence[0].baseYaw, 0.0, 1e-9);
    EXPECT_LT(
        wrappedDistance(sequence[arc::kMpcHorizon].baseYaw, goalYaw),
        wrappedDistance(0.0, goalYaw) - 1e-3);
}

TEST(GraspControllerTest, BaseYawCarriesToolWhenRelativePoseHeld) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    config.lockTargetYaw = false;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(0.7, 0.0, 0.743), 0.0), 0.0);

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    const arc::Vec3d homeOffset = controller.goalBuilder().toolOffsetInBase();
    const double homeYaw = controller.goalBuilder().toolYawInBase();
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const Eigen::Isometry3d basePose = arc::misc::poseFromXyzRpy(
            sequence[i].basePosition, 0.0, 0.0, sequence[i].baseYaw);
        const arc::Vec3d toolPosition = sequence[i].eePosition
            + sequence[i].eeOrientation * config.grasp.toolOffset;
        const arc::Vec3d relativePosition = basePose.linear().transpose()
            * (toolPosition - sequence[i].basePosition);
        const arc::Mat3d relativeRotation = basePose.linear().transpose()
            * sequence[i].eeOrientation.toRotationMatrix();
        const double relativeYaw = arc::misc::rpyFromQuaternion(
            Eigen::Quaterniond(relativeRotation))[2];
        EXPECT_TRUE(relativePosition.isApprox(homeOffset, 1e-9));
        EXPECT_NEAR(arc::misc::wrapAngle(relativeYaw - homeYaw), 0.0, 1e-9);
    }
}

TEST(GraspControllerTest, InitialYawOffsetIsCorrected) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    config.lockTargetYaw = false;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(1.0, arc::Vec3d::UnitZ()));
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, 0.0, 0.743), -0.5);
    controller.setTarget(target, 0.0);

    const Eigen::Isometry3d goalTool =
        controller.goalBuilder().desiredToolPose(
            target, false, arc::Vec3d::Zero(), 1.0);
    const double goalYaw = arc::misc::wrapAngle(
        arc::misc::rpyFromQuaternion(Eigen::Quaterniond(goalTool.linear()))[2]
        - controller.goalBuilder().toolYawInBase());

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_NEAR(sequence[0].baseYaw, 1.0, 1e-9);
    EXPECT_LT(
        wrappedDistance(sequence[arc::kMpcHorizon].baseYaw, goalYaw),
        wrappedDistance(1.0, goalYaw) - 1e-3);
}

TEST(GraspControllerTest, LockedYawHoldsCurrentHeading) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    config.lockTargetYaw = true;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.2, arc::Vec3d::UnitZ()));
    controller.setTarget(makeTarget(arc::Vec3d(0.7, 0.0, 0.743), 1.5), 0.0);

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_NEAR(sequence[i].baseYaw, 0.2, 1e-9);
        EXPECT_NEAR(sequence[i].baseYawRate, 0.0, 1e-9);
    }
}

TEST(GraspControllerTest, MovingTargetShiftsBaseReference) {
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    arc::UamCommand command;
    arc::GraspTarget target = makeTarget(arc::Vec3d(0.7, 0.0, 0.743));
    controller.setTarget(target, 0.0);
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const double before =
        controller.lastSequence()[arc::kMpcHorizon].basePosition.x();

    double now = 0.0;
    for (int i = 0; i < 20; ++ i) {
        now += 0.02;
        target.pose.translation().x() += 0.005;
        target.stamp = now;
        controller.setTarget(target, now);
        ASSERT_TRUE(controller.update(
            state, now, 0.02, 1.0, false, arc::Vec3d::Zero(),
            arc::GraspState::IDLE, command));
    }
    const double after =
        controller.lastSequence()[arc::kMpcHorizon].basePosition.x();
    EXPECT_GT(after, before + 1e-3);
}

TEST(GraspControllerTest, ObstacleFieldShiftsBaseReference) {
    VerticalWallField field;
    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = makeState().jointPosition;
    config.obstacleAvoidanceEnabled = true;
    config.avoidanceClearance = 0.3;
    config.avoidanceBand = 1.0;
    config.avoidanceReplanMargin = 0.2;
    config.avoidanceBaseOffsetLimit = 0.3;
    config.avoidanceExclusionRadius = 0.0;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    controller.setObstacleField(&field);
    controller.setTarget(makeTarget(arc::Vec3d(0.7, 0.0, 0.743)), 0.0);

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        makeState(), 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_GT(sequence[0].basePosition.y(), 1e-3);
    EXPECT_NEAR(sequence[0].avoidanceClearance, 0.3, 1e-9);
    EXPECT_GT(sequence[0].baseEsdf[0], 0.1);
    EXPECT_TRUE(controller.clearanceValid());
    EXPECT_LT(controller.minClearance(), 0.3);
    EXPECT_TRUE(controller.avoidanceReplanRequested());
}

TEST(GraspControllerTest, BaseTargetMatchesWorldTarget) {
    arc::UamState state;
    state.position = arc::Vec3d(1.0, 2.0, 1.5);
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.7, arc::Vec3d::UnitZ()));
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = state.jointPosition;
    config.graspOffset = Eigen::Isometry3d::Identity();
    config.preGraspOffset = 0.0;
    config.alignPositionTolerance = 1e-3;
    config.alignVerticalTolerance = 1e-3;
    config.alignRotationTolerance = 1e-3;
    config.lockTargetYaw = false;
    arc::GraspController controller(config);

    const arc::EeState tipWorld = controller.kinematics().forwardKinematics(state, true);
    const Eigen::Matrix3d rotation = state.orientation.toRotationMatrix();
    const arc::Vec3d tipBase = rotation.transpose() * (tipWorld.position - state.position);
    const Eigen::Quaterniond tipBaseQ(
        rotation.transpose() * tipWorld.orientation.toRotationMatrix());

    arc::GraspTarget baseTarget;
    baseTarget.valid = true;
    baseTarget.stamp = 0.0;
    baseTarget.age = 0.0;
    baseTarget.pose = arc::misc::poseFromXyzQuaternion(tipBase, tipBaseQ);

    controller.setTargetBase(baseTarget);
    EXPECT_TRUE(controller.converged(state, baseTarget, false)) << "base target";

    arc::GraspTarget worldTarget = baseTarget;
    worldTarget.pose.translation() = tipWorld.position;
    worldTarget.pose.linear() = tipWorld.orientation.toRotationMatrix();

    controller.setTarget(worldTarget, 0.0);
    EXPECT_TRUE(controller.converged(state, worldTarget, false)) << "world target";
}

} // namespace