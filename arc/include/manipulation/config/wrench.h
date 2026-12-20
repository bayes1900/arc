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
                {arrivalVarianceMax, "wrench.mhe.arrival_variance_max"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(maxConsecutiveFailures >= 1, "wrench.mhe.max_failures must be >= 1");
        misc::require(initialOmegaVariance > 0.0, "wrench.mhe.initial_omega_variance must be > 0");
        misc::require(initialForceVariance > 0.0, "wrench.mhe.initial_force_variance must be > 0");
        misc::require(initialTorqueVariance > 0.0, "wrench.mhe.initial_torque_variance must be > 0");
        misc::require(initialJointVariance > 0.0, "wrench.mhe.initial_joint_variance must be > 0");
        misc::require(initialJointVelocityVariance > 0.0,
            "wrench.mhe.initial_joint_velocity_variance must be > 0");
        misc::require(processOmegaStd > 0.0, "wrench.mhe.process_omega_std must be > 0");
        misc::require(processForceStd > 0.0, "wrench.mhe.process_force_std must be > 0");
        misc::require(processTorqueStd > 0.0, "wrench.mhe.process_torque_std must be > 0");
        misc::require(processJointStd >= 0.0, "wrench.mhe.process_joint_std must be >= 0");
        misc::require(processJointVelocityStd > 0.0, "wrench.mhe.process_joint_velocity_std must be > 0");
        misc::require(measurementForceStd > 0.0, "wrench.mhe.measurement_force_std must be > 0");
        misc::require(measurementOmegaStd > 0.0, "wrench.mhe.measurement_omega_std must be > 0");
        misc::require(measurementJointStd > 0.0, "wrench.mhe.measurement_joint_std must be > 0");
        misc::require(measurementJointVelocityStd > 0.0,
            "wrench.mhe.measurement_joint_velocity_std must be > 0");
        misc::require(arrivalVarianceMin > 0.0, "wrench.mhe.arrival_variance_min must be > 0");
        misc::require(arrivalVarianceMax > arrivalVarianceMin, "wrench.mhe.arrival_variance_max must exceed min");
    }
};

struct WrenchConfig {
    bool enabled{false};
    std::string backend{"analytic"};
    bool actuatorEnabled{false};
    std::string actuatorTopic{"actuator/wrench"};
    double actuatorTimeout{0.05};
    double imuTimeout{0.05};
    double velocityFilterTau{0.04};
    double forceFilterTau{0.08};
    double torqueFilterTau{0.12};
    double calibDuration{1.0};
    double calibMaxLinearSpeed{0.05};
    double calibMaxAngularSpeed{0.2};
    double forceThreshold{0.3};
    double torqueThreshold{0.03};
    double forceSteepness{2.0};
    double torqueSteepness{2.0};
    double forceLimit{10.0};
    double torqueLimit{2.0};
    double forceRateLimit{20.0};
    double torqueRateLimit{5.0};
    WrenchMheConfig mhe;

    void readYaml(const YamlReader& section) {
        section.read("enabled", enabled);
        section.read("backend", backend);
        section.read("imu_timeout", imuTimeout);
        const YamlReader actuator = section.section("actuator");
        actuator.read("enabled", actuatorEnabled);
        actuator.read("topic", actuatorTopic);
        actuator.read("timeout", actuatorTimeout);
        actuator.rejectUnknown();
        const YamlReader filters = section.section("filters");
        filters.read("velocity_tau", velocityFilterTau);
        filters.read("force_tau", forceFilterTau);
        filters.read("torque_tau", torqueFilterTau);
        filters.rejectUnknown();
        const YamlReader calibration = section.section("calibration");
        calibration.read("duration", calibDuration);
        calibration.read("max_linear_speed", calibMaxLinearSpeed);
        calibration.read("max_angular_speed", calibMaxAngularSpeed);
        calibration.rejectUnknown();
        const YamlReader gate = section.section("gate");
        gate.read("force_threshold", forceThreshold);
        gate.read("torque_threshold", torqueThreshold);
        gate.read("force_steepness", forceSteepness);
        gate.read("torque_steepness", torqueSteepness);
        gate.rejectUnknown();
        const YamlReader limits = section.section("limits");
        limits.read("force", forceLimit);
        limits.read("torque", torqueLimit);
        limits.read("force_rate", forceRateLimit);
        limits.read("torque_rate", torqueRateLimit);
        limits.rejectUnknown();
        mhe.readYaml(section.section("mhe"));
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {actuatorTimeout, "wrench.actuator.timeout"}, {imuTimeout, "wrench.imu_timeout"},
                {velocityFilterTau, "wrench.filters.velocity_tau"},
                {forceFilterTau, "wrench.filters.force_tau"},
                {torqueFilterTau, "wrench.filters.torque_tau"},
                {calibDuration, "wrench.calibration.duration"},
                {calibMaxLinearSpeed, "wrench.calibration.max_linear_speed"},
                {calibMaxAngularSpeed, "wrench.calibration.max_angular_speed"},
                {forceThreshold, "wrench.gate.force_threshold"},
                {torqueThreshold, "wrench.gate.torque_threshold"},
                {forceSteepness, "wrench.gate.force_steepness"},
                {torqueSteepness, "wrench.gate.torque_steepness"},
                {forceLimit, "wrench.limits.force"}, {torqueLimit, "wrench.limits.torque"},
                {forceRateLimit, "wrench.limits.force_rate"},
                {torqueRateLimit, "wrench.limits.torque_rate"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(backend == "analytic" || backend == "mhe", "wrench.backend must be analytic or mhe");
        misc::require(actuatorTimeout > 0.0, "wrench.actuator.timeout must be > 0");
        misc::require(imuTimeout > 0.0, "wrench.imu_timeout must be > 0");
        misc::require(velocityFilterTau >= 0.0, "wrench.filters.velocity_tau must be >= 0");
        misc::require(forceFilterTau >= 0.0, "wrench.filters.force_tau must be >= 0");
        misc::require(torqueFilterTau >= 0.0, "wrench.filters.torque_tau must be >= 0");
        misc::require(calibDuration > 0.0, "wrench.calibration.duration must be > 0");
        misc::require(calibMaxLinearSpeed > 0.0, "wrench.calibration.max_linear_speed must be > 0");
        misc::require(calibMaxAngularSpeed > 0.0, "wrench.calibration.max_angular_speed must be > 0");
        misc::require(forceThreshold >= 0.0, "wrench.gate.force_threshold must be >= 0");
        misc::require(torqueThreshold >= 0.0, "wrench.gate.torque_threshold must be >= 0");
        misc::require(forceSteepness > 0.0, "wrench.gate.force_steepness must be > 0");
        misc::require(torqueSteepness > 0.0, "wrench.gate.torque_steepness must be > 0");
        misc::require(forceLimit >= 0.0, "wrench.limits.force must be >= 0");
        misc::require(torqueLimit >= 0.0, "wrench.limits.torque must be >= 0");
        misc::require(forceRateLimit >= 0.0, "wrench.limits.force_rate must be >= 0");
        misc::require(torqueRateLimit >= 0.0, "wrench.limits.torque_rate must be >= 0");
        mhe.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "wrench: enabled=" << (enabled ? "true" : "false")
            << " backend=" << backend
            << " actuator=" << (actuatorEnabled ? "true" : "false")
            << " actuator_topic=" << actuatorTopic;
        return out.str();
    }
};

} // arc