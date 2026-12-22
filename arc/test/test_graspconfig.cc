#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/config/manipulation.h>

#include "test_urdf.h"

namespace {

std::filesystem::path writeTempFile(const std::filesystem::path& directory, const std::string& name, const std::string& content) {
    const std::filesystem::path path = directory / name;
    std::ofstream stream(path);
    stream << content;
    return path;
}

std::string withRobotDescription(const std::string& yaml) {
    const std::string description =
        "  description_file: " + arc_test::urdfPath() + "\n";
    const std::string marker = "robot:\n";
    const std::size_t pos = yaml.find(marker);
    if (pos != std::string::npos) {
        return yaml.substr(0, pos + marker.size()) + description
            + yaml.substr(pos + marker.size());
    }
    return "robot:\n" + description + yaml;
}

TEST(ManipulationConfigTest, DefaultsAreValidAndSummarized) {
    arc::ManipulationConfig missingDescription;
    EXPECT_THROW(missingDescription.validate(), std::runtime_error);
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    EXPECT_NO_THROW(config.validate());
    EXPECT_EQ(config.robot.aircraftType, "quadrotor");
    EXPECT_DOUBLE_EQ(config.run.controlRate, 100.0);
    const std::string summary = config.summary();
    EXPECT_NE(summary.find("run:"), std::string::npos);
    EXPECT_NE(summary.find("robot:"), std::string::npos);
    EXPECT_NE(summary.find("controller:"), std::string::npos);
    EXPECT_NE(summary.find("mpc:"), std::string::npos);
    EXPECT_NE(summary.find("tasks:"), std::string::npos);
    EXPECT_NE(summary.find("safety:"), std::string::npos);
    EXPECT_NE(summary.find("wrench:"), std::string::npos);
    EXPECT_EQ(summary.find("arm_dynamics:"), std::string::npos);
}

TEST(ManipulationConfigTest, NestedYamlOverridesRuntimeStructs) {
    const arc::ManipulationConfig config = arc::ManipulationConfig::loadText(withRobotDescription(
        "run:\n"
        "  control_rate: 200.0\n"
        "  min_target_z: 0.4\n"
        "  task_type: press_button\n"
        "robot:\n"
        "  aircraft_type: full_act\n"
        "  arm:\n"
        "    home_joint: [0.1, 0.2, 0.3, 0.4]\n"
        "    joint_kp: [10, 20, 30, 40]\n"
        "    joint_kd: [1, 2, 3, 4]\n"
        "    payload_mass: 0.2\n"
        "controller:\n"
        "  hover:\n"
        "    position_gain: 3.0\n"
        "  tracker:\n"
        "    velocity_gain: 0.5\n"
        "  trajectory:\n"
        "    base_reference_omega: 4.0\n"
        "mpc:\n"
        "  constraints:\n"
        "    max_linear_velocity: 3.0\n"
        "    max_angular_velocity: 2.5\n"
        "    max_joint_velocity: 2.0\n"
        "  warmup:\n"
        "    enabled: false\n"
        "    interval: 0.1\n"
        "tasks:\n"
        "  gripper:\n"
        "    closed: 0.05\n"
        "    closed_position: 0.04\n"
        "  grasp:\n"
        "    offset:\n"
        "      position: [0.01, 0.02, 0.03]\n"
        "      rpy: [0.1, 0.2, 0.3]\n"
        "    align_tolerance:\n"
        "      position: 0.05\n"
        "      rotation: 0.1\n"
        "    verify:\n"
        "      stable_duration: 0.2\n"
        "  tool:\n"
        "    contact:\n"
        "      depth: 0.01\n"
        "safety:\n"
        "  odom_timeout: 1.0\n"
        "  max_solver_failures: 20\n"
        "wrench:\n"
        "  enabled: true\n"
        "  backend: mhe\n"
        "  mhe:\n"
        "    max_failures: 7\n"
        "    initial_omega_variance: 2.0\n"
        "    process_joint_std: 0.2\n"
        "    measurement_joint_std: 0.05\n"
    ));
    EXPECT_EQ(config.robot.descriptionFile, arc_test::urdfPath());
    EXPECT_DOUBLE_EQ(config.run.controlRate, 200.0);
    EXPECT_DOUBLE_EQ(config.run.minTargetZ, 0.4);
    EXPECT_EQ(config.run.taskType, "press_button");
    EXPECT_EQ(config.robot.aircraftType, "full_act");
    EXPECT_DOUBLE_EQ(config.robot.arm.homeJoint[3], 0.4);
    EXPECT_DOUBLE_EQ(config.robot.arm.jointKp[2], 30.0);
    EXPECT_DOUBLE_EQ(config.robot.arm.jointKd[1], 2.0);
    EXPECT_DOUBLE_EQ(config.robot.arm.payloadMass, 0.2);
    EXPECT_DOUBLE_EQ(config.controller.hover.positionGain, 3.0);
    EXPECT_DOUBLE_EQ(config.tasks.grasp.offsetPosition.y(), 0.02);
    EXPECT_DOUBLE_EQ(config.tasks.grasp.offsetRpy[2], 0.3);
    EXPECT_DOUBLE_EQ(config.tasks.grasp.alignPositionTolerance, 0.05);
    EXPECT_DOUBLE_EQ(config.controller.tracker.velocityGain, 0.5);
    EXPECT_DOUBLE_EQ(config.controller.trajectory.baseReferenceOmega, 4.0);
    EXPECT_DOUBLE_EQ(config.mpc.constraints.maxLinearVelocity, 3.0);
    EXPECT_DOUBLE_EQ(config.mpc.constraints.maxAngularVelocity, 2.5);
    EXPECT_DOUBLE_EQ(config.mpc.constraints.maxJointVelocity, 2.0);
    EXPECT_FALSE(config.mpc.warmup.enabled);
    EXPECT_DOUBLE_EQ(config.mpc.warmup.interval, 0.1);
    EXPECT_DOUBLE_EQ(config.tasks.gripper.closed, 0.05);
    EXPECT_DOUBLE_EQ(config.tasks.tool.contact.depth, 0.01);
    EXPECT_DOUBLE_EQ(config.tasks.grasp.verify.stableDuration, 0.2);
    EXPECT_DOUBLE_EQ(config.safety.odomTimeout, 1.0);
    EXPECT_EQ(config.safety.maxSolverFailures, 20);
    EXPECT_TRUE(config.wrench.enabled);
    EXPECT_EQ(config.wrench.backend, "mhe");
    EXPECT_EQ(config.wrench.mhe.maxConsecutiveFailures, 7);
    EXPECT_DOUBLE_EQ(config.wrench.mhe.initialOmegaVariance, 2.0);
    EXPECT_DOUBLE_EQ(config.wrench.mhe.processJointStd, 0.2);
    EXPECT_DOUBLE_EQ(config.wrench.mhe.measurementJointStd, 0.05);

    EXPECT_DOUBLE_EQ(config.robot.arm.homeJoint[0], 0.1);
    EXPECT_DOUBLE_EQ(config.tasks.gripper.closed, 0.05);
    EXPECT_DOUBLE_EQ(config.tasks.tool.contact.depth, 0.01);
    EXPECT_DOUBLE_EQ(config.safety.odomTimeout, 1.0);
    EXPECT_EQ(config.safety.maxSolverFailures, 20);
    EXPECT_DOUBLE_EQ(config.robot.gravity.z(), -9.81);
    EXPECT_DOUBLE_EQ(config.tasks.gripper.closedPosition, 0.04);
    EXPECT_DOUBLE_EQ(config.tasks.grasp.verify.stableDuration, 0.2);
}

TEST(ManipulationConfigTest, IntegralConfigReadsLegacyAndPerAxisKeys) {
    const arc::ManipulationConfig config = arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n"
        "  iterm:\n"
        "    force_gain: 1.5\n"
        "    torque_gain: 0.5\n"
        "    force_limit: 4.0\n"
        "    torque_limit: 0.8\n"
        "    i_gain_x: 2.0\n"
        "    i_gain_z: 3.0\n"
        "    limit_my: 0.4\n"));
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceGain.x(), 2.0);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceGain.y(), 1.5);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceGain.z(), 3.0);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueGain.x(), 0.5);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueGain.y(), 0.5);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueGain.z(), 0.5);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceLimit.x(), 4.0);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceLimit.y(), 4.0);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.forceLimit.z(), 4.0);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueLimit.x(), 0.8);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueLimit.y(), 0.4);
    EXPECT_DOUBLE_EQ(config.mpc.iterm.torqueLimit.z(), 0.8);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  iterm:\n    limit_mz: -1.0\n")), std::runtime_error);
}

TEST(ManipulationConfigTest, ReadsWrenchFiltersCalibrationAndActuatorConfig) {
    const arc::ManipulationConfig config = arc::ManipulationConfig::loadText(withRobotDescription(
        "wrench:\n"
        "  filters:\n"
        "    sensor_general:\n"
        "      num: [1, 2, 1]\n"
        "      den: [1, -0.5, 0.2]\n"
        "      gain: 0.1\n"
        "    omega_dot:\n"
        "      num: [1, 0, 0]\n"
        "      den: [1, 0, 0]\n"
        "      gain: 1.0\n"
        "    wrench:\n"
        "      num: [1, 2, 1]\n"
        "      den: [1, -0.8, 0.3]\n"
        "      gain: 0.05\n"
        "  calibration:\n"
        "    duration: 2.5\n"
        "    ext_force_thresh_calib: [4, 5, 6]\n"
        "    ext_torque_thresh_calib: [0.4, 0.5, 0.6]\n"
        "    lin_vel_thresh_calib: [0.1, 0.2, 0.3]\n"
        "    ang_vel_thresh_calib: [0.2, 0.3, 0.4]\n"
        "    lin_vel_thresh_stop: [0.5, 0.6, 0.7]\n"
        "    ang_vel_thresh_stop: [0.6, 0.7, 0.8]\n"
        "  gate:\n"
        "    force_threshold: 0.7\n"
        "    torque_threshold: 0.2\n"
        "    force_steepness: 8.0\n"
        "    torque_steepness: 9.0\n"
        "  limits:\n"
        "    force: [10, 11, 12]\n"
        "    torque: [1, 2, 3]\n"
        "  actuator:\n"
        "    thrust_type: 1\n"
        "    time_constant: 0.03\n"
        "    esc_timeout: 0.06\n"));
    EXPECT_DOUBLE_EQ(config.wrench.sensorGeneral.den[1], -0.5);
    EXPECT_DOUBLE_EQ(config.wrench.omegaDot.gain, 1.0);
    EXPECT_DOUBLE_EQ(config.wrench.wrenchFilter.gain, 0.05);
    EXPECT_DOUBLE_EQ(config.wrench.calibDuration, 2.5);
    EXPECT_EQ(config.wrench.extTorqueThreshCalib.z(), 0.6);
    EXPECT_EQ(config.wrench.linVelThreshStop.x(), 0.5);
    EXPECT_DOUBLE_EQ(config.wrench.forceThreshold, 0.7);
    EXPECT_EQ(config.wrench.extTorqueLimit.y(), 2.0);
    EXPECT_EQ(config.wrench.actuator.thrustType, 1);
    EXPECT_DOUBLE_EQ(config.wrench.actuator.timeConstant, 0.03);
    EXPECT_DOUBLE_EQ(config.wrench.actuator.escTimeout, 0.06);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "wrench:\n  actuator:\n    thrust_type: 2\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "wrench:\n  filters:\n    sensor_general:\n      den: [0, 0, 0]\n")), std::runtime_error);
}

TEST(ManipulationConfigTest, RejectsUnknownKeysAndInvalidValues) {
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("unknown_section:\n  value: 1\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("grasp_node:\n  ros__parameters:\n    mass: 4.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("run:\n  unknown_key: 1\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("controller:\n  hover:\n    unknown_key: 1\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  constraints:\n    max_torque: 2.5\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  constraints:\n    max_force: 120.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "wrench:\n  actuator:\n    enabled: true\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("run:\n  control_rate: 0.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("robot:\n  aircraft_type: trirotor\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("robot:\n  com_offset: [0.0, 0.0, 0.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("robot:\n  mass: -1.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    tool_offset: [0.0, 0.0, 0.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    joint_names: [a, b, c, d]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    joint_min: [-1.0, -1.0, -1.0, -1.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    joint_max: [1.0, 1.0, 1.0, 1.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    joint_vel_max: [1.0, 1.0, 1.0, 1.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "robot:\n  arm:\n    payload_com: [0.0, 0.0, -0.05]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "controller:\n  bias:\n    torque: [0.0, 0.0, 0.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("robot:\n  arm:\n    home_joint: [0.0, 0.0]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  grasp:\n    align_tolerance:\n      position: 0.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("safety:\n  max_tilt: 2.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription("wrench:\n  backend: ekf\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "wrench:\n  inertia: [0.1, 0.1, 0.1]\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  grasp:\n    verify:\n      min_object_rise: 0.0\n")), std::runtime_error);
    EXPECT_NO_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  grasp:\n    align_stable_duration: 0.0\n")));
    EXPECT_THROW(arc::ManipulationConfig::loadText("run:\n  control_rate: 100.0\n"), std::runtime_error);
    EXPECT_NO_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "run:\n  control_rate: 100.0\n")));
    EXPECT_THROW(arc::ManipulationConfig::loadText(
        "robot:\n  description_file: relative/path.urdf\n"), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "arm_dynamics:\n  links: []\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "arm_dynamics:\n  unknown_key: 1\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "arm_dynamics:\n  viscous_friction: [-1.0, 0.0, 0.0, 0.0]\n")), std::runtime_error);
}

TEST(ManipulationConfigTest, RejectsInvalidRelationsAndNonFiniteScalars) {
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  output_filter_gain: 1.5\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  underact:\n    max_shift_stages: 32\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  grasp:\n    lift_height: 0.05\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  tool:\n    contact:\n      timeout: 1.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "tasks:\n  tool:\n    pull_lever:\n      timeout: 3.0\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "run:\n  control_rate: .inf\n")), std::runtime_error);
    EXPECT_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "safety:\n  odom_timeout: .nan\n")), std::runtime_error);
    EXPECT_NO_THROW(arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n  output_filter_gain: 1.0\n"
        "  underact:\n    max_shift_stages: 31\n")));
}

TEST(ManipulationConfigTest, ReadsUnderActMpcOptions) {
    const arc::ManipulationConfig config = arc::ManipulationConfig::loadText(withRobotDescription(
        "mpc:\n"
        "  recovery_angular_velocity: 1.0\n"
        "  underact:\n"
        "    max_warm_start_age: 0.2\n"
        "    warm_start_trajectory: false\n"
        "    max_shift_stages: 4\n"
        "    max_consecutive_failures: 3\n"
        "    cold_start_qp_after_failure: false\n"));
    EXPECT_DOUBLE_EQ(config.mpc.recoveryAngularVelocity, 1.0);
    EXPECT_DOUBLE_EQ(config.mpc.underact.maxWarmStartAge, 0.2);
    EXPECT_FALSE(config.mpc.underact.warmStartTrajectory);
    EXPECT_EQ(config.mpc.underact.maxShiftStages, 4);
    EXPECT_EQ(config.mpc.underact.maxConsecutiveFailures, 3);
    EXPECT_FALSE(config.mpc.underact.coldStartQpAfterFailure);
}

TEST(ManipulationConfigTest, FileLoadResolvesExtends) {
    const std::filesystem::path directory = std::filesystem::temp_directory_path() / "arc_graspconfig_test";
    std::filesystem::create_directories(directory);
    writeTempFile(directory, "overlay.yaml",
        "run:\n"
        "  min_target_z: 0.35\n");
    writeTempFile(directory, "base.yaml", withRobotDescription(
        "extends: overlay.yaml\n"
        "run:\n"
        "  control_rate: 100.0\n"
        "robot:\n"
        "  arm:\n"
        "    home_joint: [0.0, 1.0, 1.0, 1.0]\n"
        "tasks:\n"
        "  gripper:\n"
        "    open: 1.0\n"
        "    closed: 0.2\n"));
    writeTempFile(directory, "child.yaml",
        "extends:\n"
        "  - base.yaml\n"
        "run:\n"
        "  control_rate: 200.0\n"
        "robot:\n"
        "  arm:\n"
        "    reaction_enabled: false\n"
        "tasks:\n"
        "  gripper:\n"
        "    closed: 0.1\n");
    const auto childPath = directory / "child.yaml";
    const arc::ManipulationConfig config = arc::ManipulationConfig::loadFile(childPath.string());
    EXPECT_DOUBLE_EQ(config.run.controlRate, 200.0);
    EXPECT_DOUBLE_EQ(config.robot.arm.homeJoint[1], 1.0);
    EXPECT_FALSE(config.robot.arm.reactionEnabled);
    EXPECT_DOUBLE_EQ(config.tasks.gripper.open, 1.0);
    EXPECT_DOUBLE_EQ(config.tasks.gripper.closed, 0.1);
    EXPECT_DOUBLE_EQ(config.run.minTargetZ, 0.35);

    writeTempFile(directory, "cycle_a.yaml", "extends: cycle_b.yaml\n");
    writeTempFile(directory, "cycle_b.yaml", "extends: cycle_a.yaml\n");
    EXPECT_THROW(arc::ManipulationConfig::loadFile((directory / "cycle_a.yaml").string()), std::runtime_error);
    std::filesystem::remove_all(directory);
}

TEST(ManipulationConfigTest, RepositoryProfilesLoad) {
#ifdef ARC_BRINGUP_CONFIG_DIR
    const std::filesystem::path directory(ARC_BRINGUP_CONFIG_DIR);
    for (const char* name : {"grasp.yaml", "grasp_ambench.yaml", "grasp_lio.yaml", "grasp_px4.yaml",
             "grasp_fast.yaml", "grasp_baseline.yaml", "grasp_clean.yaml"}) {
        const std::filesystem::path path = directory / name;
        ASSERT_TRUE(std::filesystem::exists(path)) << name;
        EXPECT_NO_THROW(arc::ManipulationConfig::loadFile(path.string())) << name;
    }
#else
    GTEST_SKIP() << "ARC_BRINGUP_CONFIG_DIR is not defined";
#endif
}

} // namespace