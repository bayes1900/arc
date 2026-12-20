#pragma once

#include <base/iarc.h>
#include <base/yaml.h>
#include <manipulation/core/data.h>

namespace arc {

struct MpcWarmupConfig {
    bool enabled{true};
    double interval{0.05};
    double maxStateAge{0.1};

    void readYaml(const YamlReader& warmup) {
        warmup.read("enabled", enabled);
        warmup.read("interval", interval);
        warmup.read("max_state_age", maxStateAge);
        warmup.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(interval, "mpc.warmup.interval");
        misc::requireFinite(maxStateAge, "mpc.warmup.max_state_age");
        misc::require(interval > 0.0, "mpc.warmup.interval must be > 0");
        misc::require(maxStateAge > 0.0, "mpc.warmup.max_state_age must be > 0");
    }
};

struct MpcIntegralConfig {
    bool enabled{false};
    Vec3d forceGain{Vec3d::Zero()};
    Vec3d torqueGain{Vec3d::Zero()};
    Vec3d forceLimit{Vec3d::Constant(5.0)};
    Vec3d torqueLimit{Vec3d::Constant(1.0)};

    static bool readOptionalScalar_(const YamlReader& section, const std::string& key, double& value) {
        const YAML::Node node = section.readRaw(key);
        if (!node || node.IsNull()) {
            return false;
        }
        try {
            value = node.as<double>();
        } catch (const YAML::Exception& error) {
            throw std::runtime_error(section.path() + "." + key + ": " + error.what());
        }
        return true;
    }
    void readYaml(const YamlReader& section) {
        section.read("enabled", enabled);
        double scalar = 0.0;
        if (readOptionalScalar_(section, "force_gain", scalar)) {
            forceGain = Vec3d::Constant(scalar);
        }
        if (readOptionalScalar_(section, "torque_gain", scalar)) {
            torqueGain = Vec3d::Constant(scalar);
        }
        if (readOptionalScalar_(section, "force_limit", scalar)) {
            forceLimit = Vec3d::Constant(scalar);
        }
        if (readOptionalScalar_(section, "torque_limit", scalar)) {
            torqueLimit = Vec3d::Constant(scalar);
        }
        section.read("i_gain_x", forceGain[0]);
        section.read("i_gain_y", forceGain[1]);
        section.read("i_gain_z", forceGain[2]);
        section.read("i_gain_roll", torqueGain[0]);
        section.read("i_gain_pitch", torqueGain[1]);
        section.read("i_gain_yaw", torqueGain[2]);
        section.read("limit_fx", forceLimit[0]);
        section.read("limit_fy", forceLimit[1]);
        section.read("limit_fz", forceLimit[2]);
        section.read("limit_mx", torqueLimit[0]);
        section.read("limit_my", torqueLimit[1]);
        section.read("limit_mz", torqueLimit[2]);
        section.rejectUnknown();
    }
    void validate() const {
        misc::requireVec3(forceGain, "mpc.iterm.force_gain");
        misc::requireVec3(torqueGain, "mpc.iterm.torque_gain");
        misc::requireVec3(forceLimit, "mpc.iterm.force_limit");
        misc::requireVec3(torqueLimit, "mpc.iterm.torque_limit");
        for (int axis = 0; axis < 3; ++ axis) {
            misc::require(forceGain[axis] >= 0.0, "mpc.iterm.force_gain must be >= 0");
            misc::require(torqueGain[axis] >= 0.0, "mpc.iterm.torque_gain must be >= 0");
            misc::require(forceLimit[axis] >= 0.0, "mpc.iterm.force_limit must be >= 0");
            misc::require(torqueLimit[axis] >= 0.0, "mpc.iterm.torque_limit must be >= 0");
        }
    }
};

struct MpcConstraintConfig {
    double maxForce{150.0};
    double maxTorque{10.0};
    double maxActualForce{150.0};
    double maxActualTorque{20.0};
    double maxLinearVelocity{4.0};
    double maxAngularVelocity{3.0};
    double maxJointVelocity{3.0};

    void readYaml(const YamlReader& section) {
        section.read("max_force", maxForce);
        section.read("max_torque", maxTorque);
        section.read("max_actual_force", maxActualForce);
        section.read("max_actual_torque", maxActualTorque);
        section.read("max_linear_velocity", maxLinearVelocity);
        section.read("max_angular_velocity", maxAngularVelocity);
        section.read("max_joint_velocity", maxJointVelocity);
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {maxForce, "mpc.constraints.max_force"}, {maxTorque, "mpc.constraints.max_torque"},
                {maxActualForce, "mpc.constraints.max_actual_force"},
                {maxActualTorque, "mpc.constraints.max_actual_torque"},
                {maxLinearVelocity, "mpc.constraints.max_linear_velocity"},
                {maxAngularVelocity, "mpc.constraints.max_angular_velocity"},
                {maxJointVelocity, "mpc.constraints.max_joint_velocity"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(maxForce >= 0.0, "mpc.constraints.max_force must be >= 0");
        misc::require(maxTorque >= 0.0, "mpc.constraints.max_torque must be >= 0");
        misc::require(maxActualForce >= maxForce, "mpc.constraints.max_actual_force must be >= max_force");
        misc::require(maxActualTorque >= maxTorque, "mpc.constraints.max_actual_torque must be >= max_torque");
        misc::require(maxLinearVelocity > 0.0, "mpc.constraints.max_linear_velocity must be > 0");
        misc::require(maxAngularVelocity > 0.0, "mpc.constraints.max_angular_velocity must be > 0");
        misc::require(maxJointVelocity > 0.0, "mpc.constraints.max_joint_velocity must be > 0");
    }
};

struct MpcUnderActConfig {
    double maxWarmStartAge{0.1};
    bool warmStartTrajectory{true};
    int maxShiftStages{16};
    int maxConsecutiveFailures{2};
    bool coldStartQpAfterFailure{true};

    void readYaml(const YamlReader& section) {
        section.read("max_warm_start_age", maxWarmStartAge);
        section.read("warm_start_trajectory", warmStartTrajectory);
        section.read("max_shift_stages", maxShiftStages);
        section.read("max_consecutive_failures", maxConsecutiveFailures);
        section.read("cold_start_qp_after_failure", coldStartQpAfterFailure);
        section.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(maxWarmStartAge, "mpc.underact.max_warm_start_age");
        misc::require(maxWarmStartAge >= 0.0, "mpc.underact.max_warm_start_age must be >= 0");
        misc::require(maxShiftStages >= 0 && maxShiftStages <= kMpcHorizon - 1,
            "mpc.underact.max_shift_stages must be in [0, kMpcHorizon - 1]");
        misc::require(maxConsecutiveFailures >= 1,
            "mpc.underact.max_consecutive_failures must be >= 1");
    }
};

struct MpcConfig {
    double recoveryAngularVelocity{2.0};
    double outputFilterGain{0.6};
    double actuationLatency{0.0};
    double actuatorTimeConstant{0.02};
    double recoveryTimeout{3.0};
    MpcUnderActConfig underact;
    MpcWarmupConfig warmup;
    MpcIntegralConfig iterm;
    MpcConstraintConfig constraints;

    void readYaml(const YamlReader& section) {
        section.read("recovery_angular_velocity", recoveryAngularVelocity);
        section.read("output_filter_gain", outputFilterGain);
        section.read("actuation_latency", actuationLatency);
        section.read("actuator_time_constant", actuatorTimeConstant);
        section.read("recovery_timeout", recoveryTimeout);
        underact.readYaml(section.section("underact"));
        warmup.readYaml(section.section("warmup"));
        iterm.readYaml(section.section("iterm"));
        constraints.readYaml(section.section("constraints"));
        section.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(recoveryAngularVelocity, "mpc.recovery_angular_velocity");
        misc::requireFinite(outputFilterGain, "mpc.output_filter_gain");
        misc::requireFinite(actuationLatency, "mpc.actuation_latency");
        misc::requireFinite(actuatorTimeConstant, "mpc.actuator_time_constant");
        misc::requireFinite(recoveryTimeout, "mpc.recovery_timeout");
        misc::require(recoveryAngularVelocity > 0.0, "mpc.recovery_angular_velocity must be > 0");
        misc::require(outputFilterGain >= 0.0 && outputFilterGain <= 1.0,
            "mpc.output_filter_gain must be in [0, 1]");
        misc::require(actuationLatency >= 0.0, "mpc.actuation_latency must be >= 0");
        misc::require(actuatorTimeConstant > 0.0, "mpc.actuator_time_constant must be > 0");
        misc::require(recoveryTimeout >= 0.0, "mpc.recovery_timeout must be >= 0");
        underact.validate();
        warmup.validate();
        iterm.validate();
        constraints.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "mpc: force=" << constraints.maxForce
            << " torque=" << constraints.maxTorque
            << " recovery_ang_vel=" << recoveryAngularVelocity
            << " filter=" << outputFilterGain << " latency=" << actuationLatency
            << " actuator_tau=" << actuatorTimeConstant
            << " warmup=" << (warmup.enabled ? "true" : "false")
            << " iterm=" << (iterm.enabled ? "true" : "false")
            << " recovery=" << recoveryTimeout;
        return out.str();
    }
};
} // arc
