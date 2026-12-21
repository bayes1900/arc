#include <gtest/gtest.h>

#include <manipulation/wrench/estimator.h>

namespace {

arc::WrenchConfig makeConfig() {
    arc::WrenchConfig config;
    config.enabled = true;
    config.velocityFilterTau = 0.0;
    config.forceFilterTau = 0.0;
    config.torqueFilterTau = 0.0;
    config.calibDuration = 0.5;
    config.forceThreshold = 0.0;
    config.torqueThreshold = 0.0;
    config.forceLimit = 100.0;
    config.torqueLimit = 100.0;
    config.forceRateLimit = 1e6;
    config.torqueRateLimit = 1e6;
    return config;
}

arc::WrenchModel makeModel() {
    return arc::WrenchModel{1.0, arc::Vec3d(0.0, 0.0, -9.81), arc::Mat3d::Identity()};
}

arc::WrenchEstimator makeEstimator(const arc::WrenchConfig& config=makeConfig()) {
    return arc::WrenchEstimator(config, makeModel());
}

arc::UamState makeState(double stamp) {
    arc::UamState state;
    state.stamp = stamp;
    state.orientation = Eigen::Quaterniond::Identity();
    return state;
}

arc::WrenchCommand hoverCommand() {
    arc::WrenchCommand command;
    command.force = arc::Vec3d(0.0, 0.0, 1.0 * 9.81);
    command.torque.setZero();
    return command;
}

TEST(WrenchEstimatorTest, CalibratesAtRestAndOutputsForce) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    arc::WrenchEstimate estimate;
    for (int i = 0; i < 12; ++ i) {
        state.stamp = 0.1 * i;
        estimate = estimator.update(state, command, 0.1, true);
    }
    EXPECT_TRUE(estimator.running());
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 0.0, 1e-9);

    state.stamp = 1.3;
    state.velocity.z() = 0.1;
    estimate = estimator.update(state, command, 0.1, false);
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 1.0, 1e-6);
}

TEST(WrenchEstimatorTest, RawForceTracksPseudoMeasurement) {
    arc::WrenchEstimator estimator = makeEstimator();
    const arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    estimator.update(state, command, 0.1, false);
    EXPECT_FALSE(estimator.rawValid());
    state.stamp = 0.1;
    estimator.update(state, command, 0.1, false);
    EXPECT_TRUE(estimator.rawValid());
    EXPECT_NEAR(estimator.rawForce().z(), 0.0, 1e-6);
    state.stamp = 0.2;
    state.velocity.z() = 0.1;
    estimator.update(state, command, 0.1, false);
    EXPECT_NEAR(estimator.rawForce().z(), 1.0, 1e-6);
}

TEST(WrenchEstimatorTest, ImuSpecificForceProvidesRawForce) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::UamState state = makeState(0.0);
    arc::WrenchCommand command;
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.specificForceBody = arc::Vec3d(2.0, 0.0, 0.0);
    imu.angularVelocityBody = arc::Vec3d::Zero();
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    state.stamp = 0.1;
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    EXPECT_TRUE(estimator.rawValid());
    EXPECT_NEAR(estimator.rawForce().x(), 2.0, 1e-9);
    EXPECT_NEAR(estimator.rawForce().y(), 0.0, 1e-9);
    EXPECT_NEAR(estimator.rawForce().z(), 0.0, 1e-9);
}

TEST(WrenchEstimatorTest, ImuAngularVelocityChangeProvidesRawTorque) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::UamState state = makeState(0.0);
    arc::WrenchCommand command;
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.angularVelocityBody = arc::Vec3d::Zero();
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    imu.angularVelocityBody = arc::Vec3d(0.1, 0.0, 0.0);
    state.stamp = 0.1;
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    EXPECT_TRUE(estimator.rawValid());
    EXPECT_NEAR(estimator.rawTorque().x(), 1.0, 1e-9);
}

TEST(WrenchEstimatorTest, InertiaUpdateDoesNotResetCalibration) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 12; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    const arc::Mat3d inertia = arc::Mat3d::Identity() * 2.0;
    arc::WrenchModel model = makeModel();
    model.inertia = inertia;
    estimator.setModel(model);
    EXPECT_TRUE(estimator.running());
    EXPECT_FALSE(estimator.calibrating());
    for (int i = 0; i < 3; ++ i) {
        state.stamp = 1.3 + 0.1 * i;
        const arc::WrenchEstimate estimate = estimator.update(state, command, 0.1, false);
        EXPECT_TRUE(estimate.valid);
    }
}

TEST(WrenchEstimatorTest, StopsCalibrationWhenNotAllowed) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    estimator.update(state, command, 0.1, true);
    state.stamp = 0.1;
    estimator.update(state, command, 0.1, true);
    ASSERT_TRUE(estimator.calibrating());
    state.stamp = 0.2;
    const arc::WrenchEstimate estimate = estimator.update(state, command, 0.1, false);
    EXPECT_FALSE(estimate.valid);
    EXPECT_FALSE(estimator.calibrating());
    EXPECT_FALSE(estimator.running());
    for (int i = 3; i < 20; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, false);
        EXPECT_FALSE(estimator.running());
    }
}

TEST(WrenchEstimatorTest, DisabledProducesInvalidEstimate) {
    arc::WrenchConfig config = makeConfig();
    config.enabled = false;
    arc::WrenchEstimator estimator(config, makeModel());
    arc::UamState state = makeState(0.0);
    const arc::WrenchEstimate estimate = estimator.update(
        state, hoverCommand(), 0.1, true);
    EXPECT_FALSE(estimate.valid);
}

} // namespace