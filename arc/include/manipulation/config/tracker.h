#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct TrackerConfig {
    double maxMeasurementAge{0.3};
    double maxUpdateGap{1.0};
    double maxPositionJump{0.08};
    double maxOrientationJump{0.6};
    double positionGain{0.9};
    double velocityGain{0.3};
    double measurementVelocityGain{0.0};
    double orientationGain{0.9};
    double angularVelocityGain{0.3};
    double maxPredictionHorizon{0.1};
    double maxLinearVelocity{1.0};
    double maxAngularVelocity{1.0};
    int maxLostFrames{3};

    void readYaml(const YamlReader& section) {
        section.read("max_measurement_age", maxMeasurementAge);
        section.read("max_update_gap", maxUpdateGap);
        section.read("max_position_jump", maxPositionJump);
        section.read("max_orientation_jump", maxOrientationJump);
        section.read("position_gain", positionGain);
        section.read("velocity_gain", velocityGain);
        section.read("measurement_velocity_gain", measurementVelocityGain);
        section.read("orientation_gain", orientationGain);
        section.read("angular_velocity_gain", angularVelocityGain);
        section.read("max_prediction_horizon", maxPredictionHorizon);
        section.read("max_linear_velocity", maxLinearVelocity);
        section.read("max_angular_velocity", maxAngularVelocity);
        section.read("max_lost_frames", maxLostFrames);
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {maxMeasurementAge, "controller.tracker.max_measurement_age"},
                {maxUpdateGap, "controller.tracker.max_update_gap"},
                {maxPositionJump, "controller.tracker.max_position_jump"},
                {maxOrientationJump, "controller.tracker.max_orientation_jump"},
                {positionGain, "controller.tracker.position_gain"},
                {velocityGain, "controller.tracker.velocity_gain"},
                {measurementVelocityGain, "controller.tracker.measurement_velocity_gain"},
                {orientationGain, "controller.tracker.orientation_gain"},
                {angularVelocityGain, "controller.tracker.angular_velocity_gain"},
                {maxPredictionHorizon, "controller.tracker.max_prediction_horizon"},
                {maxLinearVelocity, "controller.tracker.max_linear_velocity"},
                {maxAngularVelocity, "controller.tracker.max_angular_velocity"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(maxMeasurementAge > 0.0, "controller.tracker.max_measurement_age must be > 0");
        misc::require(maxUpdateGap > 0.0, "controller.tracker.max_update_gap must be > 0");
        misc::require(maxPositionJump > 0.0, "controller.tracker.max_position_jump must be > 0");
        misc::require(maxOrientationJump > 0.0, "controller.tracker.max_orientation_jump must be > 0");
        misc::require(positionGain >= 0.0 && positionGain <= 1.0,
            "controller.tracker.position_gain must be in [0, 1]");
        misc::require(velocityGain >= 0.0 && velocityGain <= 1.0,
            "controller.tracker.velocity_gain must be in [0, 1]");
        misc::require(measurementVelocityGain >= 0.0 && measurementVelocityGain <= 1.0,
            "controller.tracker.measurement_velocity_gain must be in [0, 1]");
        misc::require(orientationGain >= 0.0 && orientationGain <= 1.0,
            "controller.tracker.orientation_gain must be in [0, 1]");
        misc::require(angularVelocityGain >= 0.0 && angularVelocityGain <= 1.0,
            "controller.tracker.angular_velocity_gain must be in [0, 1]");
        misc::require(maxPredictionHorizon >= 0.0, "controller.tracker.max_prediction_horizon must be >= 0");
        misc::require(maxLinearVelocity > 0.0, "controller.tracker.max_linear_velocity must be > 0");
        misc::require(maxAngularVelocity > 0.0, "controller.tracker.max_angular_velocity must be > 0");
        misc::require(maxLostFrames >= 1, "controller.tracker.max_lost_frames must be >= 1");
    }
};

} // arc