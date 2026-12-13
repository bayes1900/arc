#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>

namespace arc {

struct SafetyConfig {
    double odomTimeout{0.05};
    double jointTimeout{0.05};
    double maxTargetAge{0.15};
    double maxSolveTimeMs{20.0};
    double maxTilt{0.5};
    double jointMargin{0.05};
    int solverHoldFailures{2};
    int maxSolverFailures{5};
    int maxRecoveryEpisodes{3};
    double lioHoldTimeout{0.3};
    double lioAbortTimeout{5.0};
    double clearanceHoldThreshold{0.06};
};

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
    bool lioHealthEnabled{false};
    bool lioDegraded{false};
    double lioDegradedFor{0.0};
    std::string lioReason;
    bool clearanceValid{false};
    double clearance{0.0};
};

struct SafetyOutput {
    SafetyAction action{SafetyAction::OK};
    std::string reason;
};

class SafetyMonitor {
public:
    explicit SafetyMonitor(const SafetyConfig& config = SafetyConfig(),
        const GraspParams& grasp = GraspParams())
        : config_(config)
        , grasp_(grasp)
    {
        config_.solverHoldFailures = std::max(1, config_.solverHoldFailures);
        config_.maxSolverFailures = std::max(
            config_.solverHoldFailures, config_.maxSolverFailures);
        config_.maxRecoveryEpisodes = std::max(1, config_.maxRecoveryEpisodes);
    }

    SafetyOutput tick(const SafetyInput& input) {
        if (input.emergencyStop) {
            return {SafetyAction::LAND, "emergency stop"};
        }
        if (!input.hasState) {
            return {SafetyAction::HOLD, "state unavailable"};
        }
        if (input.now - input.odomStamp > config_.odomTimeout) {
            return {SafetyAction::HOLD, "odometry timeout"};
        }
        if (input.now - input.jointStamp > config_.jointTimeout) {
            return {SafetyAction::HOLD, "joint state timeout"};
        }
        if (input.targetValid && input.targetAge > config_.maxTargetAge) {
            return {SafetyAction::HOLD, "target stale"};
        }
        if (input.lioHealthEnabled && input.lioDegraded) {
            if (input.lioDegradedFor >= config_.lioAbortTimeout) {
                return {SafetyAction::ABORT, "lio degraded"};
            }
            if (input.lioDegradedFor >= config_.lioHoldTimeout) {
                return {SafetyAction::HOLD,
                    input.lioReason.empty() ? "lio degraded" : input.lioReason};
            }
        }
        if (std::abs(input.state.orientation.toRotationMatrix()(2, 2))
            < std::cos(config_.maxTilt)) {
            return {SafetyAction::ABORT, "tilt limit"};
        }
        if (input.clearanceValid
            && input.clearance < config_.clearanceHoldThreshold) {
            return {SafetyAction::HOLD, "obstacle clearance"};
        }
        for (int i = 0; i < 4; ++ i) {
            if (input.state.jointPosition[i] < grasp_.jointMin[i] + config_.jointMargin
                || input.state.jointPosition[i] > grasp_.jointMax[i] - config_.jointMargin) {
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
        if (input.solveTimeMs > config_.maxSolveTimeMs) {
            if (solverTimeoutHold_) {
                solverTimeoutHold_ = false;
                return {SafetyAction::OK, ""};
            }
            solverTimeoutHold_ = true;
            return {SafetyAction::HOLD, "solver timeout"};
        }
        solverTimeoutHold_ = false;
        return {SafetyAction::OK, ""};
    }

    void reset() {
        solverFailures_ = 0;
        solverTimeoutHold_ = false;
        recoveryEpisodes_ = 0;
        inRecovery_ = false;
    }

    private:
    SafetyConfig config_;
    GraspParams grasp_;
    int solverFailures_{0};
    int recoveryEpisodes_{0};
    bool solverTimeoutHold_{false};
    bool inRecovery_{false};
};

} // arc
