#include <gtest/gtest.h>

#include <manipulation/wrench/estimator.h>

namespace {

arc::WrenchEstimatorParams makeParams() {
    arc::WrenchEstimatorParams params;
    params.enabled = true;
    params.mass = 1.0;
    params.inertia = arc::Vec3d(1.0, 1.0, 1.0);
    params.velocityFilterTau = 0.0;
    params.forceFilterTau = 0.0;
    params.torqueFilterTau = 0.0;
    params.calibDuration = 0.5;
    params.forceThreshold = 0.0;
    params.torqueThreshold = 0.0;
    params.forceLimit = 100.0;
    params.torqueLimit = 100.0;
    params.forceRateLimit = 0.0;
    params.torqueRateLimit = 0.0;
    return params;
}

arc::UamState makeState(double stamp) {
    arc::UamState state;
    state.stamp = stamp;
    state.orientation = Eigen::Quaterniond::Identity();
    return state;
}

arc::UamCommand hoverCommand() {
    arc::UamCommand command;
    command.force = arc::Vec3d(0.0, 0.0, 1.0 * 9.81);
    command.torque.setZero();
    return command;
}

TEST(WrenchEstimatorTest, CalibratesAtRestAndOutputsForce) {
    arc::WrenchEstimator estimator(makeParams());
    arc::UamCommand command = hoverCommand();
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
    arc::WrenchEstimator estimator(makeParams());
    const arc::UamCommand command = hoverCommand();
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

TEST(WrenchEstimatorTest, DisabledProducesInvalidEstimate) {
    arc::WrenchEstimatorParams params = makeParams();
    params.enabled = false;
    arc::WrenchEstimator estimator(params);
    arc::UamState state = makeState(0.0);
    const arc::WrenchEstimate estimate = estimator.update(
        state, hoverCommand(), 0.1, true);
    EXPECT_FALSE(estimate.valid);
}

} // namespace