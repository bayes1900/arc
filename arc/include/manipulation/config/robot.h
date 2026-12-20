#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct ArmConfig {
    Vec4d homeJoint{0.0, 1.4, 1.3, 1.4};
    Vec4d jointKp{50.0, 50.0, 50.0, 50.0};
    Vec4d jointKd{1.0, 1.0, 1.0, 1.0};
    bool reactionEnabled{true};
    double reactionGain{1.0};
    double payloadMass{0.05};

    Vec4d commandAcceleration(const Vec4d& jointCommand, const Vec4d& jointPosition, const Vec4d& jointVelocity) const {
        Vec4d acceleration;
        for (int i = 0; i < 4; ++ i) {
            acceleration[i] = jointKp[i] * (jointCommand[i] - jointPosition[i]) - jointKd[i] * jointVelocity[i];
        }
        return acceleration;
    }
    void readYaml(const YamlReader& arm) {
        arm.readVec4("home_joint", homeJoint);
        arm.readVec4("joint_kp", jointKp);
        arm.readVec4("joint_kd", jointKd);
        arm.read("reaction_enabled", reactionEnabled);
        arm.read("reaction_gain", reactionGain);
        arm.read("payload_mass", payloadMass);
        arm.rejectUnknown();
    }
    void validate() const {
        misc::requireVec4(homeJoint, "robot.arm.home_joint");
        misc::requireVec4(jointKp, "robot.arm.joint_kp");
        misc::requireVec4(jointKd, "robot.arm.joint_kd");
        misc::require((jointKp.array() >= 0.0).all(), "robot.arm.joint_kp must be >= 0");
        misc::require((jointKd.array() >= 0.0).all(), "robot.arm.joint_kd must be >= 0");
        misc::requireFinite(payloadMass, "robot.arm.payload_mass");
        misc::requireFinite(reactionGain, "robot.arm.reaction_gain");
        misc::require(payloadMass >= 0.0, "robot.arm.payload_mass must be >= 0");
        misc::require(reactionGain >= 0.0, "robot.arm.reaction_gain must be >= 0");
    }
};

struct RobotConfig {
    std::string aircraftType{"quadrotor"};
    std::string descriptionFile;
    Vec3d gravity{0.0, 0.0, -9.81};
    ArmConfig arm;

    void readYaml(const YamlReader& section) {
        section.read("aircraft_type", aircraftType);
        section.read("description_file", descriptionFile);
        section.readVec3("gravity", gravity);
        arm.readYaml(section.section("arm"));
        section.rejectUnknown();
    }
    void validate() const {
        misc::require(aircraftType == "quadrotor" || aircraftType == "full_act", "robot.aircraft_type must be quadrotor or full_act");
        misc::require(!descriptionFile.empty() && std::filesystem::path(descriptionFile).is_absolute(), "robot.description_file must be a non-empty absolute path");
        misc::requireVec3(gravity, "robot.gravity");
        arm.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "robot: aircraft=" << aircraftType
            << " urdf=" << (descriptionFile.empty() ? "<unset>" : descriptionFile)
            << " arm_home=" << misc::vec4Text(arm.homeJoint)
            << " arm_kp=" << misc::vec4Text(arm.jointKp)
            << " arm_kd=" << misc::vec4Text(arm.jointKd);
        return out.str();
    }
};

} // arc
