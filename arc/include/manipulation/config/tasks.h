#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct GripperConfig {
    double open{1.0};
    double closed{0.10};
    double closedPosition{0.048};

    void readYaml(const YamlReader& gripper) {
        gripper.read("open", open);
        gripper.read("closed", closed);
        gripper.read("closed_position", closedPosition);
        gripper.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(open, "tasks.gripper.open");
        misc::requireFinite(closed, "tasks.gripper.closed");
        misc::requireFinite(closedPosition, "tasks.gripper.closed_position");
        misc::require(open > closed, "tasks.gripper.open must exceed closed");
        misc::require(closedPosition >= 0.0, "tasks.gripper.closed_position must be >= 0");
    }
};

struct VerifyConfig {
    double stableDuration{0.5};
    double minEffort{0.0};
    bool requireEffort{false};
    double minObjectRise{0.08};

    void readYaml(const YamlReader& verify) {
        verify.read("stable_duration", stableDuration);
        verify.read("min_effort", minEffort);
        verify.read("require_effort", requireEffort);
        verify.read("min_object_rise", minObjectRise);
        verify.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(stableDuration, "tasks.grasp.verify.stable_duration");
        misc::requireFinite(minEffort, "tasks.grasp.verify.min_effort");
        misc::requireFinite(minObjectRise, "tasks.grasp.verify.min_object_rise");
        misc::require(stableDuration >= 0.0, "tasks.grasp.verify.stable_duration must be >= 0");
        misc::require(minEffort >= 0.0, "tasks.grasp.verify.min_effort must be >= 0");
        misc::require(!requireEffort || minEffort > 0.0, "tasks.grasp.verify.min_effort must be > 0 when require_effort is true");
        misc::require(minObjectRise > 0.0, "tasks.grasp.verify.min_object_rise must be > 0");
    }
};

struct GraspTaskConfig {
    bool approach{true};
    Vec3d approachAxisInTarget{0.0, 0.0, -1.0};
    double approachOffset{0.12};
    Vec3d offsetPosition{0.0, 0.0, 0.0};
    Vec3d offsetRpy{0.0, 0.0, 0.5 * __pi__};
    bool lockTargetYaw{false};
    double alignPositionTolerance{0.012};
    double alignRotationTolerance{0.15};
    double approachPositionTolerance{0.06};
    double approachRotationTolerance{0.2};
    double targetStableDuration{0.3};
    double targetLostTimeout{0.5};
    double approachTimeout{15.0};
    double alignTimeout{20.0};
    double alignStableDuration{0.2};
    double closeTimeout{5.0};
    double liftDuration{4.0};
    double minLiftDuration{0.3};
    double verifyTimeout{2.0};
    double placeDuration{2.0};
    double retreatDuration{1.0};
    double liftHeight{0.10};
    int maxRetries{3};
    VerifyConfig verify;

    Eigen::Isometry3d graspOffset() const {
        return misc::poseFromXyzRpy(offsetPosition, offsetRpy[0], offsetRpy[1], offsetRpy[2]);
    }
    void readYaml(const YamlReader& grasp) {
        grasp.read("approach", approach);
        grasp.readVec3("approach_axis", approachAxisInTarget);
        grasp.read("approach_offset", approachOffset);
        const YamlReader offset = grasp.section("offset");
        offset.readVec3("position", offsetPosition);
        offset.readVec3("rpy", offsetRpy);
        offset.rejectUnknown();
        grasp.read("lock_target_yaw", lockTargetYaw);
        const YamlReader align = grasp.section("align_tolerance");
        align.read("position", alignPositionTolerance);
        align.read("rotation", alignRotationTolerance);
        align.rejectUnknown();
        const YamlReader approachTolerance = grasp.section("approach_tolerance");
        approachTolerance.read("position", approachPositionTolerance);
        approachTolerance.read("rotation", approachRotationTolerance);
        approachTolerance.rejectUnknown();
        grasp.read("target_stable_duration", targetStableDuration);
        grasp.read("target_lost_timeout", targetLostTimeout);
        grasp.read("approach_timeout", approachTimeout);
        grasp.read("align_timeout", alignTimeout);
        grasp.read("align_stable_duration", alignStableDuration);
        grasp.read("close_timeout", closeTimeout);
        grasp.read("lift_duration", liftDuration);
        grasp.read("min_lift_duration", minLiftDuration);
        grasp.read("verify_timeout", verifyTimeout);
        grasp.read("place_duration", placeDuration);
        grasp.read("retreat_duration", retreatDuration);
        grasp.read("lift_height", liftHeight);
        grasp.read("max_retries", maxRetries);
        verify.readYaml(grasp.section("verify"));
        grasp.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {approachOffset, "tasks.grasp.approach_offset"},
                {alignPositionTolerance, "tasks.grasp.align_tolerance.position"},
                {alignRotationTolerance, "tasks.grasp.align_tolerance.rotation"},
                {approachPositionTolerance, "tasks.grasp.approach_tolerance.position"},
                {approachRotationTolerance, "tasks.grasp.approach_tolerance.rotation"},
                {targetStableDuration, "tasks.grasp.target_stable_duration"},
                {targetLostTimeout, "tasks.grasp.target_lost_timeout"},
                {approachTimeout, "tasks.grasp.approach_timeout"},
                {alignTimeout, "tasks.grasp.align_timeout"},
                {alignStableDuration, "tasks.grasp.align_stable_duration"},
                {closeTimeout, "tasks.grasp.close_timeout"},
                {liftDuration, "tasks.grasp.lift_duration"},
                {minLiftDuration, "tasks.grasp.min_lift_duration"},
                {verifyTimeout, "tasks.grasp.verify_timeout"},
                {placeDuration, "tasks.grasp.place_duration"},
                {retreatDuration, "tasks.grasp.retreat_duration"},
                {liftHeight, "tasks.grasp.lift_height"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::requireVec3(approachAxisInTarget, "tasks.grasp.approach_axis");
        misc::require(approachAxisInTarget.norm() > 1e-6, "tasks.grasp.approach_axis must be non-zero");
        misc::require(approachOffset >= 0.0, "tasks.grasp.approach_offset must be >= 0");
        misc::requireVec3(offsetPosition, "tasks.grasp.offset.position");
        misc::requireVec3(offsetRpy, "tasks.grasp.offset.rpy");
        misc::require(alignPositionTolerance > 0.0, "tasks.grasp.align_tolerance.position must be > 0");
        misc::require(alignRotationTolerance > 0.0, "tasks.grasp.align_tolerance.rotation must be > 0");
        misc::require(approachPositionTolerance > 0.0, "tasks.grasp.approach_tolerance.position must be > 0");
        misc::require(approachRotationTolerance > 0.0, "tasks.grasp.approach_tolerance.rotation must be > 0");
        misc::require(targetStableDuration >= 0.0, "tasks.grasp.target_stable_duration must be >= 0");
        misc::require(targetLostTimeout > 0.0, "tasks.grasp.target_lost_timeout must be > 0");
        misc::require(approachTimeout > 0.0, "tasks.grasp.approach_timeout must be > 0");
        misc::require(alignTimeout > 0.0, "tasks.grasp.align_timeout must be > 0");
        misc::require(alignStableDuration >= 0.0, "tasks.grasp.align_stable_duration must be >= 0");
        misc::require(closeTimeout > 0.0, "tasks.grasp.close_timeout must be > 0");
        misc::require(liftDuration > 0.0, "tasks.grasp.lift_duration must be > 0");
        misc::require(minLiftDuration >= 0.0, "tasks.grasp.min_lift_duration must be >= 0");
        misc::require(verifyTimeout > 0.0, "tasks.grasp.verify_timeout must be > 0");
        misc::require(placeDuration > 0.0, "tasks.grasp.place_duration must be > 0");
        misc::require(retreatDuration > 0.0, "tasks.grasp.retreat_duration must be > 0");
        misc::require(liftHeight >= 0.0, "tasks.grasp.lift_height must be >= 0");
        misc::require(maxRetries >= 0, "tasks.grasp.max_retries must be >= 0");
        verify.validate();
        misc::require(liftHeight >= verify.minObjectRise,
            "tasks.grasp.lift_height must be >= tasks.grasp.verify.min_object_rise");
    }
};

struct ContactConfig {
    double depth{0.02};
    double duration{0.5};
    double stableDuration{0.1};
    double holdDuration{0.4};
    double timeout{6.0};
    double alongTolerance{0.006};
    double lateralTolerance{0.025};
    double rotationTolerance{0.1};

    void readYaml(const YamlReader& contact) {
        contact.read("depth", depth);
        contact.read("duration", duration);
        contact.read("stable_duration", stableDuration);
        contact.read("hold_duration", holdDuration);
        contact.read("timeout", timeout);
        contact.read("along_tolerance", alongTolerance);
        contact.read("lateral_tolerance", lateralTolerance);
        contact.read("rotation_tolerance", rotationTolerance);
        contact.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {depth, "tasks.tool.contact.depth"}, {duration, "tasks.tool.contact.duration"},
                {stableDuration, "tasks.tool.contact.stable_duration"},
                {holdDuration, "tasks.tool.contact.hold_duration"},
                {timeout, "tasks.tool.contact.timeout"},
                {alongTolerance, "tasks.tool.contact.along_tolerance"},
                {lateralTolerance, "tasks.tool.contact.lateral_tolerance"},
                {rotationTolerance, "tasks.tool.contact.rotation_tolerance"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(depth >= 0.0, "tasks.tool.contact.depth must be >= 0");
        misc::require(duration > 0.0, "tasks.tool.contact.duration must be > 0");
        misc::require(stableDuration >= 0.0, "tasks.tool.contact.stable_duration must be >= 0");
        misc::require(holdDuration >= 0.0, "tasks.tool.contact.hold_duration must be >= 0");
        misc::require(timeout > 0.0, "tasks.tool.contact.timeout must be > 0");
        misc::require(timeout > duration + stableDuration + holdDuration,
            "tasks.tool.contact.timeout must exceed duration + stable_duration + hold_duration");
        misc::require(alongTolerance > 0.0, "tasks.tool.contact.along_tolerance must be > 0");
        misc::require(lateralTolerance > 0.0, "tasks.tool.contact.lateral_tolerance must be > 0");
        misc::require(rotationTolerance > 0.0, "tasks.tool.contact.rotation_tolerance must be > 0");
    }
};

struct DirectionalTaskConfig {
    Vec3d startOffset{Vec3d::Zero()};
    Vec3d direction{1.0, 0.0, 0.0};
    double distance{0.0};
    double duration{1.0};
    double timeout{2.0};

    void readYaml(const YamlReader& section) {
        section.readVec3("start_offset", startOffset);
        section.readVec3("direction", direction);
        section.read("distance", distance);
        section.read("duration", duration);
        section.read("timeout", timeout);
        section.rejectUnknown();
    }
    void validate(const char* prefix, double extraTime) const {
        const std::string name(prefix);
        misc::requireVec3(startOffset, name + ".start_offset");
        misc::requireVec3(direction, name + ".direction");
        misc::requireFinite(distance, name + ".distance");
        misc::requireFinite(duration, name + ".duration");
        misc::requireFinite(timeout, name + ".timeout");
        misc::require(direction.norm() > 1e-6, name + ".direction must be non-zero");
        misc::require(distance >= 0.0, name + ".distance must be >= 0");
        misc::require(duration > 0.0, name + ".duration must be > 0");
        misc::require(timeout > 0.0, name + ".timeout must be > 0");
        misc::require(timeout > duration + extraTime,
            name + ".timeout must exceed duration + contact.stable_duration + contact.hold_duration");
    }
};

struct PullLeverConfig : DirectionalTaskConfig {
    PullLeverConfig() {
        startOffset = Vec3d(0.0, 0.10, -0.09);
        direction = Vec3d(0.0, -1.0, -0.4);
        distance = 0.30;
        duration = 3.0;
        timeout = 12.0;
    }
    void readYaml(const YamlReader& section) {
        DirectionalTaskConfig::readYaml(section);
    }
    void validate(double extraTime) const {
        DirectionalTaskConfig::validate("tasks.tool.pull_lever", extraTime);
    }
};

struct PushSliderConfig : DirectionalTaskConfig {
    PushSliderConfig() {
        startOffset = Vec3d(0.057, 0.0, -0.01);
        direction = Vec3d(-1.0, 0.0, 0.0);
        distance = 1.02;
        duration = 7.0;
        timeout = 15.0;
    }
    void readYaml(const YamlReader& section) {
        DirectionalTaskConfig::readYaml(section);
    }
    void validate(double extraTime) const {
        DirectionalTaskConfig::validate("tasks.tool.push_slider", extraTime);
    }
};

struct ToolTaskConfig {
    double positionTolerance{0.02};
    double rotationTolerance{0.1};
    Vec3d approachAxisInTarget{0.0, 0.0, -1.0};
    double reachOffset{0.25};
    double reachStableDuration{0.15};
    double reachTimeout{10.0};
    ContactConfig contact;
    double retreatDistance{0.25};
    double retreatDuration{1.0};
    double targetLostTimeout{0.5};
    PullLeverConfig pullLever;
    PushSliderConfig pushSlider;

    void readYaml(const YamlReader& tool) {
        tool.read("position_tolerance", positionTolerance);
        tool.read("rotation_tolerance", rotationTolerance);
        tool.readVec3("approach_axis", approachAxisInTarget);
        tool.read("reach_offset", reachOffset);
        tool.read("reach_stable_duration", reachStableDuration);
        tool.read("reach_timeout", reachTimeout);
        tool.read("retreat_distance", retreatDistance);
        tool.read("retreat_duration", retreatDuration);
        tool.read("target_lost_timeout", targetLostTimeout);
        contact.readYaml(tool.section("contact"));
        pullLever.readYaml(tool.section("pull_lever"));
        pushSlider.readYaml(tool.section("push_slider"));
        tool.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {positionTolerance, "tasks.tool.position_tolerance"},
                {rotationTolerance, "tasks.tool.rotation_tolerance"},
                {reachOffset, "tasks.tool.reach_offset"},
                {reachStableDuration, "tasks.tool.reach_stable_duration"},
                {reachTimeout, "tasks.tool.reach_timeout"},
                {retreatDistance, "tasks.tool.retreat_distance"},
                {retreatDuration, "tasks.tool.retreat_duration"},
                {targetLostTimeout, "tasks.tool.target_lost_timeout"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(positionTolerance > 0.0, "tasks.tool.position_tolerance must be > 0");
        misc::require(rotationTolerance > 0.0, "tasks.tool.rotation_tolerance must be > 0");
        misc::requireVec3(approachAxisInTarget, "tasks.tool.approach_axis");
        misc::require(approachAxisInTarget.norm() > 1e-6, "tasks.tool.approach_axis must be non-zero");
        misc::require(reachOffset >= 0.0, "tasks.tool.reach_offset must be >= 0");
        misc::require(reachStableDuration >= 0.0, "tasks.tool.reach_stable_duration must be >= 0");
        misc::require(reachTimeout > 0.0, "tasks.tool.reach_timeout must be > 0");
        contact.validate();
        misc::require(retreatDistance >= 0.0, "tasks.tool.retreat_distance must be >= 0");
        misc::require(retreatDuration > 0.0, "tasks.tool.retreat_duration must be > 0");
        misc::require(targetLostTimeout > 0.0, "tasks.tool.target_lost_timeout must be > 0");
        const double contactExtra = contact.stableDuration + contact.holdDuration;
        pullLever.validate(contactExtra);
        pushSlider.validate(contactExtra);
    }
};

struct TasksConfig {
    GripperConfig gripper;
    GraspTaskConfig grasp;
    ToolTaskConfig tool;

    void readYaml(const YamlReader& section) {
        gripper.readYaml(section.section("gripper"));
        grasp.readYaml(section.section("grasp"));
        tool.readYaml(section.section("tool"));
        section.rejectUnknown();
    }
    void validate() const {
        gripper.validate();
        grasp.validate();
        tool.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << "tasks: gripper=(" << gripper.open << "," << gripper.closed << ","
            << gripper.closedPosition << ") grasp(approach=" << grasp.approachTimeout
            << " align=" << grasp.alignTimeout << " lift=" << grasp.liftHeight
            << " retries=" << grasp.maxRetries << ")"
            << " tool(reach_timeout=" << tool.reachTimeout
            << " contact_depth=" << tool.contact.depth << ")"
            << " verify(stable=" << grasp.verify.stableDuration
            << " rise=" << grasp.verify.minObjectRise << ")";
        return out.str();
    }
};

} // arc