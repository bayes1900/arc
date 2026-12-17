#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>

namespace arc {

enum class SkillStatus : uint8_t {
    RUNNING = 0,
    DONE = 1,
    FAILED = 2,
};

struct SkillInput {
    double now{0.0};
    bool targetValid{false};
    double targetAge{0.0};
    bool aligned{false};
    bool objectSecured{false};
    bool taskSuccess{false};
    bool mpcFault{false};
    Vec3d targetPosition{Vec3d::Zero()};
    Eigen::Quaterniond targetOrientation{1.0, 0.0, 0.0, 0.0};
    Vec3d toolPosition{Vec3d::Zero()};
    Eigen::Quaterniond toolOrientation{1.0, 0.0, 0.0, 0.0};
};

struct SkillOutput {
    SkillStatus status{SkillStatus::RUNNING};
    TaskState state{TaskState::IDLE};
    TaskResult result{TaskResult::NONE};
    int targetId{-1};
    double gripper{1.0};
    bool active{false};
    bool preGrasp{true};
    Vec3d eeOffset{Vec3d::Zero()};
    GoalMode goalMode{GoalMode::Grasp};
    bool autoRetry{false};
    std::string detail;
};

struct Skill {
    virtual ~Skill() = default;
    virtual const char* name() const = 0;
    virtual void reset(double now) = 0;
    virtual void start(int targetId, double now) {
        (void)targetId;
        reset(now);
    }
    virtual TaskState retry(double now) {
        reset(now);
        return TaskState::SEARCH;
    }
    virtual std::string detail() const {
        return {};
    }
    virtual SkillOutput initialOutput() const {
        return {};
    }
    virtual SkillOutput tick(const SkillInput& input) = 0;
};

} // arc
