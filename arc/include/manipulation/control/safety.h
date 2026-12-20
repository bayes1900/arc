#pragma once

#include <base/iarc.h>
#include <manipulation/config/controller.h>
#include <manipulation/config/safety.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>

namespace arc {

enum class SafetyAction : uint8_t {
    OK = 0,
    HOLD = 1,
    ABORT = 2,
    LAND = 3,
    RECOVER = 4,
};

struct SafetyInput {
    double now{0.0};
    double odomStamp{0.0};
    double jointStamp{0.0};
    bool hasState{false};
    bool targetValid{false};
    double targetAge{0.0};
    int solverStatus{0};
    double solveTimeMs{0.0};
    UamState state;
    bool emergencyStop{false};
    bool lioDegraded{false};
    double lioDegradedFor{0.0};
    std::string lioReason;
};

struct SafetyOutput {
    SafetyAction action{SafetyAction::OK};
    std::string reason;
};

class SafetyMonitor {
public:
    SafetyMonitor(const SafetyConfig& config, const RobotModel& robot, const GoalConfig& goal)
        : config_(config)
        , jointMin_(robot.jointMin())
        , jointMax_(robot.jointMax())
        , maxTargetAge_(goal.maxTargetAge)
    {}
    SafetyOutput tick(const SafetyInput& input) {
        if (input.emergencyStop) {
            return {SafetyAction::LAND, "emergency stop"};
        }
        if (!input.hasState) {
            return {SafetyAction::HOLD, "state unavailable"};
        }
        if (!std::isfinite(input.now) || !std::isfinite(input.odomStamp)
            || !std::isfinite(input.jointStamp) || !std::isfinite(input.targetAge)
            || !std::isfinite(input.solveTimeMs) || !std::isfinite(input.lioDegradedFor)) {
            return {SafetyAction::HOLD, "invalid safety input"};
        }
        const double odomAge = input.now - input.odomStamp;
        const double jointAge = input.now - input.jointStamp;
        if (odomAge < 0.0 || odomAge > config_.odomTimeout) {
            return {SafetyAction::HOLD, "odometry timeout"};
        }
        if (jointAge < 0.0 || jointAge > config_.jointTimeout) {
            return {SafetyAction::HOLD, "joint state timeout"};
        }
        if (!stateFinite_(input.state)) {
            return {SafetyAction::HOLD, "invalid state"};
        }
        const Eigen::Quaterniond orientation = input.state.orientation.normalized();
        if ((orientation * Vec3d::UnitZ()).z() < std::cos(config_.maxTilt)) {
            return {SafetyAction::ABORT, "tilt limit"};
        }
        for (int i = 0; i < 4; ++ i) {
            if (input.state.jointPosition[i] < jointMin_[i] + config_.jointMargin || input.state.jointPosition[i] > jointMax_[i] - config_.jointMargin) {
                return {SafetyAction::ABORT, "joint limit"};
            }
        }
        if (input.solverStatus != 0) {
            ++ solverFailures_;
        } else {
            solverFailures_ = 0;
        }
        if (solverFailures_ >= config_.maxSolverFailures) {
            return {SafetyAction::ABORT, "solver failure"};
        }
        if (solverFailures_ >= config_.solverHoldFailures) {
            if (!inRecovery_) {
                ++ recoveryEpisodes_;
                inRecovery_ = true;
            }
            if (recoveryEpisodes_ > config_.maxRecoveryEpisodes) {
                return {SafetyAction::ABORT, "solver recovery limit"};
            }
            return {SafetyAction::RECOVER, "solver degraded"};
        }
        inRecovery_ = false;
        if (input.lioDegraded) {
            if (input.lioDegradedFor < 0.0) {
                return {SafetyAction::HOLD, input.lioReason.empty() ? "lio degraded" : input.lioReason};
            }
            if (input.lioDegradedFor >= config_.lioAbortTimeout) {
                return {SafetyAction::ABORT, "lio degraded"};
            }
            if (input.lioDegradedFor >= config_.lioHoldTimeout) {
                return {SafetyAction::HOLD, input.lioReason.empty() ? "lio degraded" : input.lioReason};
            }
        }
        if (input.targetValid && input.targetAge > maxTargetAge_) {
            return {SafetyAction::HOLD, "target stale"};
        }
        if (input.solveTimeMs > config_.maxSolveTimeMs) {
            return {SafetyAction::HOLD, "solver timeout"};
        }
        return {SafetyAction::OK, ""};
    }
    void reset() {
        solverFailures_ = 0;
        recoveryEpisodes_ = 0;
        inRecovery_ = false;
    }

private:
    static bool stateFinite_(const UamState& state) {
        return state.position.allFinite() && state.velocity.allFinite()
            && state.angularVelocity.allFinite() && state.jointPosition.allFinite()
            && state.jointVelocity.allFinite()
            && state.orientation.coeffs().allFinite() && state.orientation.squaredNorm() > 1e-6;
    }

private:
    SafetyConfig config_;
    Vec4d jointMin_;
    Vec4d jointMax_;
    double maxTargetAge_;
    int solverFailures_{0};
    int recoveryEpisodes_{0};
    bool inRecovery_{false};
};

} // arc
