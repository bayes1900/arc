#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct WrenchMheConfig {
    int maxConsecutiveFailures{5};
    bool covarianceAdaptive{true};
    double initialOmegaVariance{10.0};
    double initialForceVariance{0.02};
    double initialTorqueVariance{10.0};
    double initialJointVariance{1.0};
    double initialJointVelocityVariance{1.0};
    double processOmegaStd{1.0};
    double processForceStd{1.0};
    double processTorqueStd{0.1};
    double processJointStd{0.0};
    double processJointVelocityStd{0.1};
    double measurementForceStd{0.316};
    double measurementOmegaStd{0.316};
    double measurementJointStd{0.1};
    double measurementJointVelocityStd{0.1};
    double arrivalVarianceMin{1e-6};
    double arrivalVarianceMax{1e6};

    void readYaml(const YamlReader& mhe) {
        mhe.read("max_failures", maxConsecutiveFailures);
        mhe.read("covariance_adaptive", covarianceAdaptive);
        mhe.read("initial_omega_variance", initialOmegaVariance);
        mhe.read("initial_force_variance", initialForceVariance);
        mhe.read("initial_torque_variance", initialTorqueVariance);
        mhe.read("initial_joint_variance", initialJointVariance);
        mhe.read("initial_joint_velocity_variance", initialJointVelocityVariance);
        mhe.read("process_omega_std", processOmegaStd);
        mhe.read("process_force_std", processForceStd);
        mhe.read("process_torque_std", processTorqueStd);
        mhe.read("process_joint_std", processJointStd);
        mhe.read("process_joint_velocity_std", processJointVelocityStd);
        mhe.read("measurement_force_std", measurementForceStd);
        mhe.read("measurement_omega_std", measurementOmegaStd);
        mhe.read("measurement_joint_std", measurementJointStd);
        mhe.read("measurement_joint_velocity_std", measurementJointVelocityStd);
        mhe.read("arrival_variance_min", arrivalVarianceMin);
        mhe.read("arrival_variance_max", arrivalVarianceMax);
        mhe.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
            {initialOmegaVariance, "wrench.mhe.initial_omega_variance"},
            {initialForceVariance, "wrench.mhe.initial_force_variance"},
            {initialTorqueVariance, "wrench.mhe.initial_torque_variance"},
            {initialJointVariance, "wrench.mhe.initial_joint_variance"},
            {initialJointVelocityVariance, "wrench.mhe.initial_joint_velocity_variance"},
            {processOmegaStd, "wrench.mhe.process_omega_std"},
            {processForceStd, "wrench.mhe.process_force_std"},
            {processTorqueStd, "wrench.mhe.process_torque_std"},
            {processJointStd, "wrench.mhe.process_joint_std"},
            {processJointVelocityStd, "wrench.mhe.process_joint_velocity_std"},
            {measurementForceStd, "wrench.mhe.measurement_force_std"},
            {measurementOmegaStd, "wrench.mhe.measurement_omega_std"},
            {measurementJointStd, "wrench.mhe.measurement_joint_std"},
            {measurementJointVelocityStd, "wrench.mhe.measurement_joint_velocity_std"},
            {arrivalVarianceMin, "wrench.mhe.arrival_variance_min"},
            {arrivalVarianceMax, "wrench.mhe.arrival_variance_max"}}
        ) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(maxConsecutiveFailures >= 1, "wrench.mhe.max_failures must be >= 1");
        misc::require(initialOmegaVariance > 0.0, "wrench.mhe.initial_omega_variance must be > 0");
        misc::require(initialForceVariance > 0.0, "wrench.mhe.initial_force_variance must be > 0");
        misc::require(initialTorqueVariance > 0.0, "wrench.mhe.initial_torque_variance must be > 0");
        misc::require(initialJointVariance > 0.0, "wrench.mhe.initial_joint_variance must be > 0");
        misc::require(initialJointVelocityVariance > 0.0, "wrench.mhe.initial_joint_velocity_variance must be > 0");
        misc::require(processOmegaStd > 0.0, "wrench.mhe.process_omega_std must be > 0");
        misc::require(processForceStd > 0.0, "wrench.mhe.process_force_std must be > 0");
        misc::require(processTorqueStd > 0.0, "wrench.mhe.process_torque_std must be > 0");
        misc::require(processJointStd >= 0.0, "wrench.mhe.process_joint_std must be >= 0");
        misc::require(processJointVelocityStd > 0.0, "wrench.mhe.process_joint_velocity_std must be > 0");
        misc::require(measurementForceStd > 0.0, "wrench.mhe.measurement_force_std must be > 0");
        misc::require(measurementOmegaStd > 0.0, "wrench.mhe.measurement_omega_std must be > 0");
        misc::require(measurementJointStd > 0.0, "wrench.mhe.measurement_joint_std must be > 0");
        misc::require(measurementJointVelocityStd > 0.0, "wrench.mhe.measurement_joint_velocity_std must be > 0");
        misc::require(arrivalVarianceMin > 0.0, "wrench.mhe.arrival_variance_min must be > 0");
        misc::require(arrivalVarianceMax > arrivalVarianceMin, "wrench.mhe.arrival_variance_max must exceed min");
    }
};

struct IirFilterConfig {
    Vec3d num{1.0, 0.0, 0.0};
    Vec3d den{1.0, 0.0, 0.0};
    double gain{1.0};

    void readYaml(const YamlReader& section) {
        section.readVec3("num", num);
        section.readVec3("den", den);
        section.read("gain", gain);
        section.rejectUnknown();
    }
    void validate(const std::string& prefix) const {
        misc::requireVec3(num, prefix + ".num");
        misc::requireVec3(den, prefix + ".den");
        misc::requireFinite(gain, prefix + ".gain");
        misc::require(std::abs(den[0]) > 1e-12, prefix + ".den[0] must be non-zero");
    }
};

struct WrenchActuatorConfig {
    int thrustType{0};
    double timeConstant{0.02};
    double escTimeout{0.05};

    void readYaml(const YamlReader& section) {
        section.read("thrust_type", thrustType);
        section.read("time_constant", timeConstant);
        section.read("esc_timeout", escTimeout);
        section.rejectUnknown();
    }
    void validate() const {
        misc::require(thrustType == 0 || thrustType == 1, "wrench.actuator.thrust_type must be 0 or 1");
        misc::requireFinite(timeConstant, "wrench.actuator.time_constant");
        misc::requireFinite(escTimeout, "wrench.actuator.esc_timeout");
        misc::require(timeConstant >= 0.0, "wrench.actuator.time_constant must be >= 0");
        misc::require(escTimeout > 0.0, "wrench.actuator.esc_timeout must be > 0");
    }
};

struct WrenchConfig {
    bool enabled{false};
    std::string backend{"analytic"};
    double imuTimeout{0.05};
    IirFilterConfig sensorGeneral{Vec3d(1.0, 2.0, 1.0), Vec3d(1.0, -0.7478, 0.2722), 0.1311};
    IirFilterConfig omegaDot{Vec3d(1.0, 2.0, 1.0), Vec3d(1.0, -1.1211, 0.4032), 0.0705};
    IirFilterConfig wrenchFilter{Vec3d(1.0, 2.0, 1.0), Vec3d(1.0, -1.8227, 0.8372), 0.0036};
    double calibDuration{3.0};
    Vec3d extForceThreshCalib{5.0, 5.0, 5.0};
    Vec3d extTorqueThreshCalib{0.5, 0.5, 0.5};
    Vec3d linVelThreshCalib{0.1, 0.1, 0.1};
    Vec3d angVelThreshCalib{0.1, 0.1, 0.1};
    Vec3d linVelThreshStop{0.5, 0.5, 0.5};
    Vec3d angVelThreshStop{0.5, 0.5, 0.5};
    double forceThreshold{0.6};
    double torqueThreshold{0.3};
    double forceSteepness{10.0};
    double torqueSteepness{10.0};
    Vec3d extForceLimit{50.0, 50.0, 50.0};
    Vec3d extTorqueLimit{5.0, 5.0, 5.0};
    WrenchActuatorConfig actuator;
    WrenchMheConfig mhe;

    void readYaml(const YamlReader& section) {
        section.read("enabled", enabled);
        section.read("backend", backend);
        section.read("imu_timeout", imuTimeout);
        const YamlReader filters = section.section("filters");
        sensorGeneral.readYaml(filters.section("sensor_general"));
        omegaDot.readYaml(filters.section("omega_dot"));
        wrenchFilter.readYaml(filters.section("wrench"));
        filters.rejectUnknown();
        const YamlReader calibration = section.section("calibration");
        calibration.read("duration", calibDuration);
        calibration.readVec3("ext_force_thresh_calib", extForceThreshCalib);
        calibration.readVec3("ext_torque_thresh_calib", extTorqueThreshCalib);
        calibration.readVec3("lin_vel_thresh_calib", linVelThreshCalib);
        calibration.readVec3("ang_vel_thresh_calib", angVelThreshCalib);
        calibration.readVec3("lin_vel_thresh_stop", linVelThreshStop);
        calibration.readVec3("ang_vel_thresh_stop", angVelThreshStop);
        calibration.rejectUnknown();
        const YamlReader gate = section.section("gate");
        gate.read("force_threshold", forceThreshold);
        gate.read("torque_threshold", torqueThreshold);
        gate.read("force_steepness", forceSteepness);
        gate.read("torque_steepness", torqueSteepness);
        gate.rejectUnknown();
        const YamlReader limits = section.section("limits");
        limits.readVec3("force", extForceLimit);
        limits.readVec3("torque", extTorqueLimit);
        limits.rejectUnknown();
        actuator.readYaml(section.section("actuator"));
        mhe.readYaml(section.section("mhe"));
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {imuTimeout, "wrench.imu_timeout"},
                {calibDuration, "wrench.calibration.duration"},
                {forceThreshold, "wrench.gate.force_threshold"},
                {torqueThreshold, "wrench.gate.torque_threshold"},
                {forceSteepness, "wrench.gate.force_steepness"},
                {torqueSteepness, "wrench.gate.torque_steepness"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(backend == "analytic" || backend == "mhe", "wrench.backend must be analytic or mhe");
        misc::require(imuTimeout > 0.0, "wrench.imu_timeout must be > 0");
        sensorGeneral.validate("wrench.filters.sensor_general");
        omegaDot.validate("wrench.filters.omega_dot");
        wrenchFilter.validate("wrench.filters.wrench");
        misc::require(calibDuration > 0.0, "wrench.calibration.duration must be > 0");
        for (const auto& item : std::initializer_list<std::pair<const Vec3d*, const char*>>{
                {&extForceThreshCalib, "wrench.calibration.ext_force_thresh_calib"},
                {&extTorqueThreshCalib, "wrench.calibration.ext_torque_thresh_calib"},
                {&linVelThreshCalib, "wrench.calibration.lin_vel_thresh_calib"},
                {&angVelThreshCalib, "wrench.calibration.ang_vel_thresh_calib"},
                {&linVelThreshStop, "wrench.calibration.lin_vel_thresh_stop"},
                {&angVelThreshStop, "wrench.calibration.ang_vel_thresh_stop"},
                {&extForceLimit, "wrench.limits.force"},
                {&extTorqueLimit, "wrench.limits.torque"}}) {
            misc::requireVec3(*item.first, item.second);
            misc::require((item.first->array() >= 0.0).all(), std::string(item.second) + " must be >= 0");
        }
        misc::require(forceThreshold >= 0.0, "wrench.gate.force_threshold must be >= 0");
        misc::require(torqueThreshold >= 0.0, "wrench.gate.torque_threshold must be >= 0");
        misc::require(forceSteepness > 0.0, "wrench.gate.force_steepness must be > 0");
        misc::require(torqueSteepness > 0.0, "wrench.gate.torque_steepness must be > 0");
        actuator.validate();
        mhe.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "wrench: enabled=" << (enabled ? "true" : "false")
            << " backend=" << backend
            << " actuator_type=" << actuator.thrustType;
        return out.str();
    }
};

} // arc
