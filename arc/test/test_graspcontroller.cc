#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/control/controller.h>
#include <manipulation/tasks/factory.h>

#include "test_urdf.h"

namespace {

arc::UamState makeState() {
    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    return state;
}

arc::TaskTarget makeTarget(
    const arc::Vec3d& position,
    double yaw=0.0
) {
    arc::TaskTarget target;
    target.valid = true;
    target.stamp = 0.0;
    target.age = 0.0;
    target.pose = arc::misc::poseFromXyzRpy(position, 0.0, 0.0, yaw);
    return target;
}

double wrappedDistance(double first, double second) {
    return std::abs(arc::misc::wrapAngle(first - second));
}

arc::TaskCommand idleTask(const arc::ManipulationConfig& config) {
    arc::TaskCommand task;
    task.gripper = 1.0;
    task.approach = false;
    task.goal = arc::TaskFactory::build("grasp", config.tasks).goal;
    return task;
}

class RecordingMpc : public arc::MpcSolver {
public:
    RecordingMpc(const arc::ManipulationConfig&) {
        for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
            nodeTimes_[i] = 0.02 * i;
        }
    }
    RecordingMpc(const arc::ManipulationConfig& config, const arc::RobotModel&)
        : RecordingMpc(config)
    {}
    bool initialize() override {
        return true;
    }
    const std::array<double, arc::kMpcHorizon + 1>& nodeTimes() const override {
        return nodeTimes_;
    }
    void reset() override {}
    int lastStatus() const override {
        return 0;
    }
    double solveTimeMs() const override {
        return 0.0;
    }
    bool initialized() const override {
        return true;
    }
    void setAppliedCommand(const arc::WrenchCommand&) override {}
    void setModelParameters(double, const arc::Vec3d&, const arc::Mat3d&) override {}
    void setComVelocityBody(const arc::Vec3d&) override {}
    void setComJacobian(const Eigen::Matrix<double, 3, 4>&) override {}
    void setMeasuredDt(double) override {}
    void setDisturbanceEstimate(const arc::WrenchEstimate&) override {}
    void setModelErrorWrench(const arc::Vec3d&, const arc::Vec3d&) override {}
    void setArmReactionTorque(const arc::Vec3d&) override {}
    bool warmUp(
        const arc::UamState&,
        const arc::MpcReferenceSequence&,
        arc::WrenchCommand&
    ) override {
        return true;
    }
    bool solve(
        const arc::UamState&,
        const arc::MpcReferenceSequence&,
        arc::WrenchCommand& command
    ) override {
        command.force = arc::Vec3d(0.0, 0.0, 40.0);
        return true;
    }
    bool samplePredictedComPose(
        double elapsed,
        arc::Vec3d& position,
        Eigen::Quaterniond& orientation
    ) const override {
        lastElapsed = elapsed;
        ++ sampleCount;
        position = arc::Vec3d(0.0, 0.0, 1.0);
        orientation = Eigen::Quaterniond::Identity();
        return true;
    }

    inline static double lastElapsed{-1.0};
    inline static int sampleCount{0};

private:
    std::array<double, arc::kMpcHorizon + 1> nodeTimes_{};
};

TEST(TaskControllerTest, HoverWhenTargetIsAtEe) {
    arc::UamState state = makeState();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);

    arc::TaskTarget target;
    target.stamp = 0.0;
    target.age = 0.0;
    target.valid = true;
    target.pose = arc::misc::poseFromXyzQuaternion(
        ee.position + ee.orientation * kinematics.eeToTool().translation(),
        ee.orientation);

    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = state.jointPosition;

    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    controller.setTarget(target, 0.0);

    arc::WrenchCommand command;
    for (int i = 0; i < 20; ++ i) {
        const double now = 0.01 + 0.02 * i;
        target.stamp = now;
        controller.setTarget(target, now);
        controller.update(
            state, now, 0.02, idleTask(config), command);
    }
    target.stamp = 0.41;
    controller.setTarget(target, 0.41);
    ASSERT_TRUE(controller.update(
        state, 0.41, 0.02, idleTask(config), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 3.0);
}

TEST(TaskControllerTest, PayloadChangesHoverMassAndIsClearedByReset) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::UamState state = makeState();
    config.robot.arm.homeJoint = state.jointPosition;
    state.jointPosition = config.robot.arm.homeJoint;
    arc::FullyActController controller(config);
    controller.setPayload(0.2);
    arc::WrenchCommand command = controller.hoverCommand(state, 0.02);
    EXPECT_NEAR(command.force.z(), 4.6069 * 9.81, 1e-6);
    controller.reset();
    command = controller.hoverCommand(state, 0.02);
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 1e-6);
}

TEST(TaskControllerTest, ItermSamplesPredictedPoseWithSolveStampElapsed) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.mpc.iterm.forceGain = arc::Vec3d::Constant(1.0);
    config.mpc.iterm.torqueGain = arc::Vec3d::Constant(1.0);
    arc::UamState state = makeState();
    config.robot.arm.homeJoint = state.jointPosition;
    state.jointPosition = config.robot.arm.homeJoint;
    arc::TaskControllerT<RecordingMpc> controller(config);
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, 0.0, 0.743));
    arc::TaskCommand task = idleTask(config);
    arc::WrenchCommand command;
    RecordingMpc::sampleCount = 0;
    RecordingMpc::lastElapsed = -1.0;

    state.stamp = 1.0;
    target.stamp = 1.0;
    controller.setTarget(target, 1.0);
    ASSERT_TRUE(controller.update(state, 1.0, 0.02, task, command));
    EXPECT_NEAR(RecordingMpc::lastElapsed, 0.02, 1e-12);

    state.stamp = 1.1;
    target.stamp = 1.1;
    controller.setTarget(target, 1.1);
    ASSERT_TRUE(controller.update(state, 1.1, 0.02, task, command));
    EXPECT_NEAR(RecordingMpc::lastElapsed, 0.1, 1e-12);

    state.stamp = 1.09;
    target.stamp = 1.11;
    controller.setTarget(target, 1.11);
    ASSERT_TRUE(controller.update(state, 1.11, 0.02, task, command));
    EXPECT_EQ(RecordingMpc::sampleCount, 2);
    EXPECT_NEAR(RecordingMpc::lastElapsed, 0.1, 1e-12);

    state.stamp = 2.0;
    target.stamp = 2.0;
    controller.setTarget(target, 2.0);
    ASSERT_TRUE(controller.update(state, 2.0, 0.02, task, command));
    EXPECT_EQ(RecordingMpc::sampleCount, 2);
    EXPECT_NEAR(RecordingMpc::lastElapsed, 0.1, 1e-12);

    controller.reset();
    state.stamp = 2.0;
    target.stamp = 2.0;
    controller.setTarget(target, 2.0);
    ASSERT_TRUE(controller.update(state, 2.0, 0.02, task, command));
    EXPECT_NEAR(RecordingMpc::lastElapsed, 0.02, 1e-12);
    EXPECT_EQ(RecordingMpc::sampleCount, 3);
}

TEST(TaskControllerTest, UnderActHoverUsesWrenchCommand) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = arc::Vec4d(0.0, -0.4, 0.8, -0.4);
    arc::UnderActController controller(config);
    arc::UamState state = makeState();
    state.jointPosition = config.robot.arm.homeJoint;

    arc::WrenchCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 1e-6);
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
}

TEST(TaskControllerTest, RecoveryTimeoutReportsSolverFailure) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    config.mpc.recoveryAngularVelocity = 2.0;
    config.mpc.recoveryTimeout = 0.1;
    arc::TaskControllerT<RecordingMpc> controller(config);
    arc::UamState state = makeState();
    state.angularVelocity = arc::Vec3d(0.0, 0.0, 3.0);
    arc::WrenchCommand command;
    EXPECT_TRUE(controller.update(state, 0.0, 0.02, idleTask(config), command));
    EXPECT_FALSE(controller.update(state, 0.2, 0.02, idleTask(config), command));
    EXPECT_NE(controller.solverStatus(), 0);
}

TEST(TaskControllerTest, ToolConvergedUsesTargetPoseAndOffset) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::FullyActController controller(config);
    arc::UamState state = makeState();
    const arc::Pose tool = controller.robotModel().forwardKinematics(state, true);
    arc::TaskTarget target;
    target.valid = true;
    target.pose = Eigen::Isometry3d::Identity();
    target.pose.linear() = tool.orientation.toRotationMatrix();
    target.pose.translation() = tool.position;

    arc::TaskCommand task;
    task.goal = arc::TaskFactory::build("press_button", config.tasks).goal;
    controller.setTarget(target, 0.0);
    EXPECT_TRUE(controller.converged(
        state, 0.0, task));
    const arc::Vec3d offset(0.05, 0.0, 0.0);
    task.eeOffset = offset;
    EXPECT_FALSE(controller.converged(
        state, 0.0, task));
    target.pose.translation() = tool.position - offset;
    controller.reset();
    controller.setTarget(target, 0.0);
    EXPECT_TRUE(controller.converged(
        state, 0.0, task));
}

TEST(TaskControllerTest, HoverWithoutTarget) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    arc::WrenchCommand command;
    EXPECT_FALSE(controller.update(state, 0.0, 0.02, idleTask(config), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 1e-9);
}

TEST(TaskControllerTest, HoverCorrectsAltitudeError) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::FullyActController controller(config);

    arc::UamState state = makeState();

    arc::WrenchCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 1e-6);

    state.position.z() = 0.9;
    state.velocity.z() = -0.2;
    EXPECT_FALSE(controller.update(
        state, 0.01, 0.02, idleTask(config), command));
    EXPECT_GT(command.force.z(), 4.4069 * 9.81);
}

TEST(TaskControllerTest, InvalidStateFallsBackToFiniteHover) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::FullyActController controller(config);

    arc::UamState state;
    state.position = arc::Vec3d(
        std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
    state.velocity.z() = -0.1;
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::WrenchCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.y(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.z(), 4.4069 * 9.81, 1e-6);
}

TEST(TaskControllerTest, FarTargetFirstUpdateDoesNotJump) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(2.0, 0.0, 1.0)), 0.0);

    arc::WrenchCommand command;
    for (int i = 0; i < 5; ++ i) {
        ASSERT_TRUE(controller.update(
            state, 0.01 + 0.01 * i, 0.01, idleTask(config), command));
        EXPECT_TRUE(command.force.allFinite());
        EXPECT_TRUE(command.joint.allFinite());
        EXPECT_TRUE(controller.lastSequence()[0].basePosition.isApprox(
            state.position, 1e-9));
        EXPECT_NEAR(controller.lastSequence()[0].baseYaw(), 0.0, 1e-9);
    }
}

TEST(TaskControllerTest, BasePositionPlansTowardTarget) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(2.0, 0.0, 1.0)), 0.0);

    arc::WrenchCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.01, idleTask(config), command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_TRUE(sequence[0].basePosition.isApprox(state.position, 1e-9));
    EXPECT_GT(sequence[arc::kMpcHorizon].basePosition.x(), state.position.x());
    EXPECT_LE(
        (sequence[1].basePosition - sequence[0].basePosition).norm(),
        0.25 * 0.02 + 1e-9);
}

TEST(TaskControllerTest, BaseYawPlansTowardTarget) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    config.tasks.grasp.lockTargetYaw = false;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, 0.0, 0.743), 0.6);
    controller.setTarget(target, 0.0);

    const arc::TaskCommand task = idleTask(config);
    const Eigen::Isometry3d goalTool =
        controller.goalBuilder().desiredToolPose(target, task, 0.0);
    const double goalYaw = arc::misc::wrapAngle(
        arc::misc::rpyFromQuaternion(Eigen::Quaterniond(goalTool.linear()))[2]
        - controller.goalBuilder().toolYawInBase());

    arc::WrenchCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, task, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_NEAR(sequence[0].baseYaw(), 0.0, 1e-9);
    EXPECT_LT(
        wrappedDistance(sequence[arc::kMpcHorizon].baseYaw(), goalYaw),
        wrappedDistance(0.0, goalYaw) - 1e-3);
}

TEST(TaskControllerTest, BaseYawCarriesToolWhenRelativePoseHeld) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    config.tasks.grasp.lockTargetYaw = false;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    controller.setTarget(makeTarget(arc::Vec3d(0.7, 0.0, 0.743), 0.0), 0.0);

    arc::WrenchCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    const arc::Vec3d homeOffset = controller.goalBuilder().toolOffsetInBase();
    const double homeYaw = controller.goalBuilder().toolYawInBase();
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const Eigen::Isometry3d basePose = arc::misc::poseFromXyzRpy(
            sequence[i].basePosition, 0.0, 0.0, sequence[i].baseYaw());
        const arc::Vec3d toolPosition = sequence[i].eePose.position
            + sequence[i].eePose.orientation * controller.robotModel().eeToTool().translation();
        const arc::Vec3d relativePosition = basePose.linear().transpose()
            * (toolPosition - sequence[i].basePosition);
        const arc::Mat3d relativeRotation = basePose.linear().transpose()
            * sequence[i].eePose.orientation.toRotationMatrix();
        const double relativeYaw = arc::misc::rpyFromQuaternion(
            Eigen::Quaterniond(relativeRotation))[2];
        EXPECT_TRUE(relativePosition.isApprox(homeOffset, 1e-9));
        EXPECT_NEAR(arc::misc::wrapAngle(relativeYaw - homeYaw), 0.0, 1e-9);
    }
}

TEST(TaskControllerTest, InitialYawOffsetIsCorrected) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    config.tasks.grasp.lockTargetYaw = false;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(1.0, arc::Vec3d::UnitZ()));
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, 0.0, 0.743), -0.5);
    controller.setTarget(target, 0.0);

    const arc::TaskCommand task = idleTask(config);
    const Eigen::Isometry3d goalTool =
        controller.goalBuilder().desiredToolPose(target, task, 1.0);
    const double goalYaw = arc::misc::wrapAngle(
        arc::misc::rpyFromQuaternion(Eigen::Quaterniond(goalTool.linear()))[2]
        - controller.goalBuilder().toolYawInBase());

    arc::WrenchCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, task, command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    EXPECT_NEAR(sequence[0].baseYaw(), 1.0, 1e-9);
    EXPECT_LT(
        wrappedDistance(sequence[arc::kMpcHorizon].baseYaw(), goalYaw),
        wrappedDistance(1.0, goalYaw) - 1e-3);
}

TEST(TaskControllerTest, LockedYawHoldsCurrentHeading) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    config.tasks.grasp.lockTargetYaw = true;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.2, arc::Vec3d::UnitZ()));
    controller.setTarget(makeTarget(arc::Vec3d(0.7, 0.0, 0.743), 1.5), 0.0);

    arc::WrenchCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    const arc::MpcReferenceSequence& sequence = controller.lastSequence();
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_NEAR(sequence[i].baseYaw(), 0.2, 1e-9);
    }
}

TEST(TaskControllerTest, MovingTargetShiftsBaseReference) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = makeState().jointPosition;
    arc::FullyActController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state = makeState();
    arc::WrenchCommand command;
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, 0.0, 0.743));
    controller.setTarget(target, 0.0);
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.02, idleTask(config), command));
    const double before =
        controller.lastSequence()[arc::kMpcHorizon].basePosition.x();

    double now = 0.0;
    for (int i = 0; i < 20; ++ i) {
        now += 0.02;
        target.pose.translation().x() += 0.005;
        target.stamp = now;
        controller.setTarget(target, now);
        ASSERT_TRUE(controller.update(
            state, now, 0.02, idleTask(config), command));
    }
    const double after =
        controller.lastSequence()[arc::kMpcHorizon].basePosition.x();
    EXPECT_GT(after, before + 1e-3);
}

TEST(TaskControllerTest, BaseTargetMatchesWorldTarget) {
    arc::UamState state;
    state.position = arc::Vec3d(1.0, 2.0, 1.5);
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.7, arc::Vec3d::UnitZ()));
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.arm.homeJoint = state.jointPosition;
    config.tasks.grasp.offsetPosition = arc::Vec3d::Zero();
    config.tasks.grasp.offsetRpy = arc::Vec3d::Zero();
    config.tasks.grasp.approachOffset = 0.0;
    config.tasks.grasp.alignPositionTolerance = 1e-3;
    config.tasks.grasp.alignRotationTolerance = 1e-3;
    config.tasks.grasp.lockTargetYaw = false;
    arc::FullyActController controller(config);

    const arc::Pose tipWorld = controller.robotModel().forwardKinematics(state, true);
    const Eigen::Matrix3d rotation = state.orientation.toRotationMatrix();
    const arc::Vec3d tipBase = rotation.transpose() * (tipWorld.position - state.position);
    const Eigen::Quaterniond tipBaseQ(
        rotation.transpose() * tipWorld.orientation.toRotationMatrix());

    arc::TaskTarget baseTarget;
    baseTarget.valid = true;
    baseTarget.stamp = 0.0;
    baseTarget.age = 0.0;
    baseTarget.pose = arc::misc::poseFromXyzQuaternion(tipBase, tipBaseQ);

    const arc::TaskCommand task = idleTask(config);
    controller.setTargetBase(baseTarget);
    EXPECT_TRUE(controller.converged(state, 0.0, task)) << "base target";

    arc::TaskTarget worldTarget = baseTarget;
    worldTarget.pose.translation() = tipWorld.position;
    worldTarget.pose.linear() = tipWorld.orientation.toRotationMatrix();

    controller.setTarget(worldTarget, 0.0);
    EXPECT_TRUE(controller.converged(state, 0.0, task)) << "world target";
}

TEST(TaskControllerTest, HoverHoldsJointAtEntryUntilTaskControlResumes) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::UamState state = makeState();
    arc::TaskControllerT<RecordingMpc> controller(config);
    const arc::Vec4d entryJoint(0.0, 1.4, 1.3, 1.4);
    const arc::Vec4d changedJoint(0.1, 1.2, 1.1, 1.0);
    state.jointPosition = entryJoint;
    arc::WrenchCommand command = controller.hoverCommand(state, 0.02);
    EXPECT_TRUE(command.joint.isApprox(entryJoint));
    state.jointPosition = changedJoint;
    command = controller.hoverCommand(state, 0.02);
    EXPECT_TRUE(command.joint.isApprox(entryJoint));

    const double now = 1.0;
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, 0.0, 0.743));
    target.stamp = now;
    state.stamp = now;
    controller.setTarget(target, now);
    ASSERT_TRUE(controller.update(state, now, 0.02, idleTask(config), command));

    state.jointPosition = changedJoint;
    command = controller.hoverCommand(state, 0.02);
    EXPECT_TRUE(command.joint.isApprox(changedJoint));

    controller.reset();
    const arc::Vec4d resetJoint(0.2, 1.1, 1.0, 0.9);
    state.jointPosition = resetJoint;
    command = controller.hoverCommand(state, 0.02);
    EXPECT_TRUE(command.joint.isApprox(resetJoint));
}

TEST(TaskControllerTest, HoverCommandRespectsRotorLimits) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::UnderActController controller(config);
    arc::UamState state = makeState();
    state.angularVelocity = arc::Vec3d(0.0, 0.0, 200.0);

    const arc::WrenchCommand command = controller.hoverCommand(state, 0.02);
    const arc::RobotModel& model = controller.robotModel();
    const arc::Vec3d com = model.wholeBodyParameters(
        state.jointPosition, 0.0).com;
    arc::Vec6d wrench = arc::Vec6d::Zero();
    wrench.head<3>() = state.orientation.conjugate() * command.force;
    wrench.tail<3>() = command.torque;
    arc::Vec4d thrusts = arc::Vec4d::Zero();
    ASSERT_TRUE(model.rotorThrusts(wrench, com, thrusts));
    for (int i = 0; i < 4; ++ i) {
        EXPECT_GE(thrusts[i], -1e-4);
        EXPECT_LE(thrusts[i], model.rotors()[static_cast<size_t>(i)].maxThrust + 1e-4);
    }
}

} // namespace