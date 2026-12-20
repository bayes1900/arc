#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct TrajectoryConfig {
    double referenceOmega{5.0};
    double maxLinearSpeed{0.25};
    double maxLinearAcceleration{0.5};
    double maxAngularSpeed{0.5};
    double baseReferenceOmega{3.0};
    double maxBaseLinearSpeed{0.25};
    double maxBaseLinearAcceleration{0.5};
    double baseYawReferenceOmega{3.0};
    double maxBaseYawSpeed{0.5};
    double maxBaseYawAcceleration{1.0};

    void readYaml(const YamlReader& section) {
        section.read("reference_omega", referenceOmega);
        section.read("max_linear_speed", maxLinearSpeed);
        section.read("max_linear_acceleration", maxLinearAcceleration);
        section.read("max_angular_speed", maxAngularSpeed);
        section.read("base_reference_omega", baseReferenceOmega);
        section.read("max_base_linear_speed", maxBaseLinearSpeed);
        section.read("max_base_linear_acceleration", maxBaseLinearAcceleration);
        section.read("base_yaw_reference_omega", baseYawReferenceOmega);
        section.read("max_base_yaw_speed", maxBaseYawSpeed);
        section.read("max_base_yaw_acceleration", maxBaseYawAcceleration);
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {referenceOmega, "controller.trajectory.reference_omega"},
                {maxLinearSpeed, "controller.trajectory.max_linear_speed"},
                {maxLinearAcceleration, "controller.trajectory.max_linear_acceleration"},
                {maxAngularSpeed, "controller.trajectory.max_angular_speed"},
                {baseReferenceOmega, "controller.trajectory.base_reference_omega"},
                {maxBaseLinearSpeed, "controller.trajectory.max_base_linear_speed"},
                {maxBaseLinearAcceleration, "controller.trajectory.max_base_linear_acceleration"},
                {baseYawReferenceOmega, "controller.trajectory.base_yaw_reference_omega"},
                {maxBaseYawSpeed, "controller.trajectory.max_base_yaw_speed"},
                {maxBaseYawAcceleration, "controller.trajectory.max_base_yaw_acceleration"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(referenceOmega > 0.0, "controller.trajectory.reference_omega must be > 0");
        misc::require(maxLinearSpeed > 0.0, "controller.trajectory.max_linear_speed must be > 0");
        misc::require(maxLinearAcceleration > 0.0,
            "controller.trajectory.max_linear_acceleration must be > 0");
        misc::require(maxAngularSpeed > 0.0, "controller.trajectory.max_angular_speed must be > 0");
        misc::require(baseReferenceOmega > 0.0,
            "controller.trajectory.base_reference_omega must be > 0");
        misc::require(maxBaseLinearSpeed > 0.0,
            "controller.trajectory.max_base_linear_speed must be > 0");
        misc::require(maxBaseLinearAcceleration > 0.0,
            "controller.trajectory.max_base_linear_acceleration must be > 0");
        misc::require(baseYawReferenceOmega > 0.0,
            "controller.trajectory.base_yaw_reference_omega must be > 0");
        misc::require(maxBaseYawSpeed > 0.0,
            "controller.trajectory.max_base_yaw_speed must be > 0");
        misc::require(maxBaseYawAcceleration > 0.0,
            "controller.trajectory.max_base_yaw_acceleration must be > 0");
    }
};

} // arc