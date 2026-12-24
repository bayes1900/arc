#include <gtest/gtest.h>

#include <manipulation/wrench/estimator.h>
#include <manipulation/wrench/imu.h>

namespace {

arc::IirFilterConfig identityFilter() {
    return arc::IirFilterConfig{
        arc::Vec3d(1.0, 0.0, 0.0),
        arc::Vec3d(1.0, 0.0, 0.0),
        1.0,
    };
}

arc::WrenchConfig makeConfig() {
    arc::WrenchConfig config;
    config.enabled = true;
    config.sensorGeneral = identityFilter();
    config.omegaDot = identityFilter();
    config.wrenchFilter = identityFilter();
    config.calibDuration = 0.5;
    config.forceThreshold = 0.0;
    config.torqueThreshold = 0.0;
    config.forceSteepness = 1000.0;
    config.torqueSteepness = 1000.0;
    config.extForceLimit = arc::Vec3d::Constant(100.0);
    config.extTorqueLimit = arc::Vec3d::Constant(100.0);
    config.actuator.thrustType = 0;
    config.actuator.timeConstant = 0.0;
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
    for (int i = 0; i < 14; ++ i) {
        state.stamp = 0.1 * i;
        estimate = estimator.update(state, command, 0.1, true);
    }
    EXPECT_TRUE(estimator.running());
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 0.0, 1e-9);

    state.stamp = 1.5;
    state.velocity.z() = 0.1;
    estimate = estimator.update(state, command, 0.1, false);
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 1.0, 1e-6);
}

TEST(WrenchEstimatorTest, MeasurementTracksPseudoMeasurement) {
    arc::WrenchEstimator estimator = makeEstimator();
    const arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    estimator.update(state, command, 0.1, false);
    EXPECT_FALSE(estimator.measurementValid());
    state.stamp = 0.1;
    estimator.update(state, command, 0.1, false);
    EXPECT_TRUE(estimator.measurementValid());
    EXPECT_NEAR(estimator.measurementForceWorld().z(), 0.0, 1e-6);
    state.stamp = 0.2;
    state.velocity.z() = 0.1;
    estimator.update(state, command, 0.1, false);
    EXPECT_NEAR(estimator.measurementForceWorld().z(), 1.0, 1e-6);
    EXPECT_NEAR(estimator.rawDistForceWorld().z(), 1.0, 1e-6);
}

TEST(WrenchEstimatorTest, ImuSpecificForceProvidesMeasurement) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::UamState state = makeState(0.0);
    arc::WrenchCommand command;
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.stamp = 0.1;
    imu.specificForceBody = arc::Vec3d(2.0, 0.0, 0.0);
    imu.angularVelocityBody = arc::Vec3d::Zero();
    imu.angularAccelerationBody = arc::Vec3d::Zero();
    imu.angularAccelerationValid = true;
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    EXPECT_TRUE(estimator.measurementValid());
    EXPECT_NEAR(estimator.measurementForceWorld().x(), 2.0, 1e-9);
    EXPECT_NEAR(estimator.measurementForceWorld().y(), 0.0, 1e-9);
    EXPECT_NEAR(estimator.measurementForceWorld().z(), 0.0, 1e-9);
}

TEST(WrenchEstimatorTest, ImuSpecificForceFilterIsIndependentOfAngularVelocity) {
    arc::WrenchConfig config = makeConfig();
    config.sensorGeneral = arc::IirFilterConfig{
        arc::Vec3d(1.0, 0.0, 0.0),
        arc::Vec3d(1.0, -0.5, 0.0),
        0.5,
    };
    arc::WrenchEstimator estimator(config, makeModel());
    arc::UamState state = makeState(0.0);
    arc::WrenchCommand command;
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.specificForceBody = arc::Vec3d(0.0, 0.0, 10.0);
    imu.angularVelocityBody = arc::Vec3d(1.0, 0.0, 0.0);
    imu.angularAccelerationValid = true;
    for (int i = 0; i < 6; ++ i) {
        state.stamp = 0.1 * i;
        imu.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
        ASSERT_TRUE(estimator.measurementValid());
        EXPECT_NEAR(estimator.measurementForceWorld().z(), 10.0, 1e-9);
    }
}

TEST(WrenchEstimatorTest, ImuAngularAccelerationProvidesTorque) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::UamState state = makeState(0.0);
    arc::WrenchCommand command;
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.stamp = 0.1;
    imu.angularVelocityBody = arc::Vec3d::Zero();
    imu.angularAccelerationBody = arc::Vec3d(1.0, 0.0, 0.0);
    imu.angularAccelerationValid = true;
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    EXPECT_TRUE(estimator.measurementValid());
    EXPECT_NEAR(estimator.measurementTorqueBody().x(), 1.0, 1e-9);
}

TEST(WrenchEstimatorTest, FivePointPreprocessorRecoversConstantAngularAcceleration) {
    arc::ImuWrenchPreprocessor preprocessor;
    const double alpha = 2.0;
    const double h = 0.005;
    arc::WrenchImuSample processed;
    for (int i = 0; i < 6; ++ i) {
        arc::WrenchImuSample raw;
        raw.valid = true;
        raw.stamp = 100.0 + i * h;
        raw.angularVelocityBody = arc::Vec3d(alpha * raw.stamp, 0.0, 0.0);
        EXPECT_TRUE(preprocessor.update(raw, processed));
        if (i < 4) {
            EXPECT_TRUE(processed.angularAccelerationBody.isZero(1e-9));
        } else {
            EXPECT_NEAR(processed.angularAccelerationBody.x(), alpha, 1e-9);
        }
    }
}

TEST(WrenchEstimatorTest, PreprocessorRejectsDuplicateStamp) {
    arc::ImuWrenchPreprocessor preprocessor;
    arc::WrenchImuSample processed;
    arc::WrenchImuSample raw;
    raw.valid = true;
    raw.stamp = 1.0;
    raw.angularVelocityBody = arc::Vec3d(0.1, 0.0, 0.0);
    EXPECT_TRUE(preprocessor.update(raw, processed));
    EXPECT_FALSE(preprocessor.update(raw, processed));
    raw.stamp = 1.01;
    raw.angularVelocityBody = arc::Vec3d(0.2, 0.0, 0.0);
    EXPECT_TRUE(preprocessor.update(raw, processed));
}

TEST(WrenchEstimatorTest, InertiaUpdateDoesNotResetCalibration) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 14; ++ i) {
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
        state.stamp = 1.5 + 0.1 * i;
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

TEST(WrenchEstimatorTest, RequiresSmallWrenchToStartCalibration) {
    arc::WrenchConfig config = makeConfig();
    config.extForceThreshCalib = arc::Vec3d::Constant(1.0);
    config.extTorqueThreshCalib = arc::Vec3d::Constant(0.5);
    arc::WrenchEstimator estimator(config, makeModel());
    arc::WrenchCommand command;
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 4; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    EXPECT_FALSE(estimator.calibrating());
    EXPECT_FALSE(estimator.running());

    command = hoverCommand();
    for (int i = 4; i < 8; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    EXPECT_TRUE(estimator.calibrating() || estimator.running());
}

TEST(WrenchEstimatorTest, RunningStopsWhenVelocityExceedsStopThreshold) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 14; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    state.stamp = 1.5;
    state.velocity.x() = 2.0;
    const arc::WrenchEstimate estimate = estimator.update(state, command, 0.1, false);
    EXPECT_FALSE(estimate.valid);
    EXPECT_FALSE(estimator.running());
    EXPECT_FALSE(estimator.calibrating());
    EXPECT_TRUE(estimator.suspended());
    EXPECT_TRUE(estimator.calibrationValid());
}

TEST(WrenchEstimatorTest, SuspendedRecoversWithoutRecalibration) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 14; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    state.stamp = 1.5;
    state.velocity.x() = 2.0;
    arc::WrenchEstimate estimate = estimator.update(state, command, 0.1, false);
    EXPECT_FALSE(estimate.valid);
    EXPECT_TRUE(estimator.suspended());
    EXPECT_TRUE(estimator.calibrationValid());

    state.stamp = 1.6;
    state.velocity.setZero();
    estimate = estimator.update(state, command, 0.1, false);
    EXPECT_TRUE(estimator.running());
    EXPECT_FALSE(estimator.suspended());
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 0.0, 1e-9);
}

TEST(WrenchEstimatorTest, ModelChangeMarksCalibrationStaleAndRecalibrates) {
    arc::WrenchEstimator estimator = makeEstimator();
    const arc::WrenchCommand command = hoverCommand();
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 14; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    arc::WrenchModel model = makeModel();
    model.mass = 2.0;
    estimator.setModel(model);
    EXPECT_TRUE(estimator.running());
    EXPECT_FALSE(estimator.calibrating());
    EXPECT_FALSE(estimator.suspended());
    EXPECT_TRUE(estimator.calibrationValid());
    EXPECT_TRUE(estimator.calibrationStale());

    arc::WrenchCommand newCommand = hoverCommand();
    newCommand.force = arc::Vec3d(0.0, 0.0, 2.0 * 9.81);
    state.stamp = 1.4;
    arc::WrenchEstimate estimate = estimator.update(state, newCommand, 0.1, true);
    EXPECT_FALSE(estimate.valid);
    EXPECT_TRUE(estimator.calibrating());
    for (int i = 0; i < 6; ++ i) {
        state.stamp = 1.5 + 0.1 * i;
        estimator.update(state, newCommand, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    EXPECT_FALSE(estimator.calibrationStale());
    state.stamp = 2.2;
    estimate = estimator.update(state, newCommand, 0.1, true);
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 0.0, 1e-9);
}

TEST(WrenchEstimatorTest, CalibrationAbortPreservesPreviousOffset) {
    arc::WrenchEstimator estimator = makeEstimator();
    arc::WrenchCommand command = hoverCommand();
    command.force = arc::Vec3d(0.0, 0.0, 9.0);
    arc::UamState state = makeState(0.0);
    for (int i = 0; i < 14; ++ i) {
        state.stamp = 0.1 * i;
        estimator.update(state, command, 0.1, true);
    }
    ASSERT_TRUE(estimator.running());
    EXPECT_TRUE(estimator.calibrationValid());
    arc::WrenchModel model = makeModel();
    model.mass = 2.0;
    estimator.setModel(model);
    EXPECT_TRUE(estimator.calibrationStale());

    arc::WrenchCommand newCommand = hoverCommand();
    newCommand.force = arc::Vec3d(0.0, 0.0, 2.0 * 9.81 - 1.0);
    state.stamp = 1.4;
    arc::WrenchEstimate estimate = estimator.update(state, newCommand, 0.1, true);
    EXPECT_FALSE(estimate.valid);
    ASSERT_TRUE(estimator.calibrating());
    EXPECT_TRUE(estimator.calibrationValid());

    state.stamp = 1.5;
    estimate = estimator.update(state, newCommand, 0.1, false);
    EXPECT_FALSE(estimate.valid);
    EXPECT_FALSE(estimator.calibrating());
    EXPECT_TRUE(estimator.running());
    EXPECT_TRUE(estimator.calibrationValid());
    EXPECT_TRUE(estimator.calibrationStale());

    state.stamp = 1.6;
    estimate = estimator.update(state, newCommand, 0.1, false);
    EXPECT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.z(), 0.19, 1e-9);
}

TEST(WrenchEstimatorTest, UsesEscActuatorFeedbackWhenMeasured) {
    arc::WrenchConfig config = makeConfig();
    config.actuator.thrustType = 1;
    arc::WrenchEstimator estimator(config, makeModel());
    arc::WrenchCommand command;
    command.force = arc::Vec3d(0.0, 0.0, 5.0);
    arc::UamState state = makeState(0.0);
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.angularAccelerationValid = true;
    arc::WrenchActuatorSample actuator;
    actuator.valid = true;
    actuator.forceWorld = arc::Vec3d(0.0, 0.0, 2.0);
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu, actuator);
    EXPECT_NEAR(estimator.measurementForceWorld().z(), -2.0, 1e-9);

    estimator.reset();
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    EXPECT_NEAR(estimator.measurementForceWorld().z(), -5.0, 1e-9);
}

TEST(WrenchEstimatorTest, CommandPathAppliesDelayAndBiquad) {
    arc::WrenchConfig config = makeConfig();
    config.actuator.thrustType = 0;
    config.actuator.timeConstant = 0.02;
    arc::WrenchEstimator estimator(config, makeModel());
    arc::WrenchCommand command;
    command.force = arc::Vec3d(0.0, 0.0, 1.0);
    arc::UamState state = makeState(0.0);
    arc::WrenchImuSample imu;
    imu.valid = true;
    imu.angularAccelerationValid = true;
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    const double alpha = 0.1 / (0.1 + 0.02);
    EXPECT_NEAR(estimator.measurementForceWorld().z(), -alpha, 1e-9);
    estimator.update(state, command, 0.1, false, arc::Vec3d::Zero(), imu);
    const double second = alpha + (1.0 - alpha) * alpha;
    EXPECT_NEAR(estimator.measurementForceWorld().z(), -second, 1e-9);
}

TEST(WrenchEstimatorTest, Vec4BiquadFiltersEachRotorIndependently) {
    arc::Vec4Biquad filter;
    arc::IirFilterConfig config;
    config.num = arc::Vec3d(0.5, 0.0, 0.0);
    config.den = arc::Vec3d(1.0, 0.0, 0.0);
    config.gain = 1.0;
    filter.configure(config);
    const std::array<double, 4> output = filter.filter({{1.0, 2.0, 3.0, 4.0}});
    EXPECT_NEAR(output[0], 0.5, 1e-12);
    EXPECT_NEAR(output[1], 1.0, 1e-12);
    EXPECT_NEAR(output[2], 1.5, 1e-12);
    EXPECT_NEAR(output[3], 2.0, 1e-12);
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
