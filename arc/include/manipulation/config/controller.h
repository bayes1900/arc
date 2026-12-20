#pragma once

#include <base/iarc.h>
#include <base/yaml.h>
#include <manipulation/config/tracker.h>
#include <manipulation/config/trajectory.h>

namespace arc {

struct HoverConfig {
    double positionGain{1.0};
    double velocityGain{2.0};
    double maxAcceleration{2.0};

    double attitudeGain{10.0};
    double rateGain{3.0};
    double attitudeKi{2.0};
    double attitudeIntegralLimit{2.0};

    void readYaml(const YamlReader& hover) {
        hover.read("position_gain", positionGain);
        hover.read("velocity_gain", velocityGain);
        hover.read("max_acceleration", maxAcceleration);
        hover.read("attitude_gain", attitudeGain);
        hover.read("rate_gain", rateGain);
        hover.read("attitude_ki", attitudeKi);
        hover.read("attitude_integral_limit", attitudeIntegralLimit);
        hover.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {positionGain, "controller.hover.position_gain"},
                {velocityGain, "controller.hover.velocity_gain"},
                {maxAcceleration, "controller.hover.max_acceleration"},
                {attitudeGain, "controller.hover.attitude_gain"},
                {rateGain, "controller.hover.rate_gain"},
                {attitudeKi, "controller.hover.attitude_ki"},
                {attitudeIntegralLimit, "controller.hover.attitude_integral_limit"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(positionGain >= 0.0, "controller.hover.position_gain must be >= 0");
        misc::require(velocityGain >= 0.0, "controller.hover.velocity_gain must be >= 0");
        misc::require(maxAcceleration >= 0.0, "controller.hover.max_acceleration must be >= 0");
        misc::require(attitudeGain >= 0.0, "controller.hover.attitude_gain must be >= 0");
        misc::require(rateGain >= 0.0, "controller.hover.rate_gain must be >= 0");
        misc::require(attitudeKi >= 0.0, "controller.hover.attitude_ki must be >= 0");
        misc::require(attitudeIntegralLimit >= 0.0, "controller.hover.attitude_integral_limit must be >= 0");
    }
};

struct GoalConfig {
    double minBaseHeight{0.3};
    double maxTargetAge{0.15};

    void readYaml(const YamlReader& goal) {
        goal.read("min_base_height", minBaseHeight);
        goal.read("max_target_age", maxTargetAge);
        goal.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(minBaseHeight, "controller.goal.min_base_height");
        misc::requireFinite(maxTargetAge, "controller.goal.max_target_age");
        misc::require(minBaseHeight >= 0.0, "controller.goal.min_base_height must be >= 0");
        misc::require(maxTargetAge > 0.0, "controller.goal.max_target_age must be > 0");
    }
};

struct ControllerConfig {
    HoverConfig hover;
    GoalConfig goal;
    TrajectoryConfig trajectory;
    TrackerConfig tracker;

    void readYaml(const YamlReader& section) {
        hover.readYaml(section.section("hover"));
        goal.readYaml(section.section("goal"));
        trajectory.readYaml(section.section("trajectory"));
        tracker.readYaml(section.section("tracker"));
        section.rejectUnknown();
    }
    void validate() const {
        hover.validate();
        goal.validate();
        trajectory.validate();
        tracker.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "controller: hover(pos=" << hover.positionGain
            << " vel=" << hover.velocityGain
            << " acc=" << hover.maxAcceleration
            << " att=" << hover.attitudeGain
            << " rate=" << hover.rateGain << ")"
            << " goal(min_base_height=" << goal.minBaseHeight
            << " max_target_age=" << goal.maxTargetAge << ")"
            << " trajectory(base_omega=" << trajectory.baseReferenceOmega
            << " max_lin=" << trajectory.maxLinearSpeed << ")"
            << " tracker(vel_gain=" << tracker.velocityGain << ")";
        return out.str();
    }
};

} // arc
