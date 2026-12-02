#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>

namespace arc {

struct SafetyConfig {
    double odomTimeout{0.05};
    double jointTimeout{0.05};
    double targetTimeout{0.3};
    double maxSolveTimeMs{20.0};
    double maxTilt{0.5};
    double jointMargin{0.05};
    double minClearance{0.15};
    double minBattery{0.2};
    int solverHoldFailures{2};
    int maxSolverFailures{5};
    int maxRecoveryEpisodes{3};
    Vec4d jointMin{Vec4d(-0.5 * GRASP_PI, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * GRASP_PI, 2.6, 2.6, 2.6)};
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
    double targetStamp{0.0};
    bool hasState{false};
    bool targetValid{false};
    int solverStatus{0};
    double solveTimeMs{0.0};
    UamState state;
    double clearance{std::numeric_limits<double>::infinity()};
    double battery{1.0};
    bool communicationOk{true};
    bool emergencyStop{false};
};

struct SafetyOutput {
    SafetyAction action{SafetyAction::OK};
    std::string reason;
};

class SafetyMonitor {
public:
    explicit SafetyMonitor(const SafetyConfig& config = SafetyConfig())
        : config_(config)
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
        if (!input.communicationOk) {
            return {SafetyAction::LAND, "communication lost"};
        }
        if (input.battery < config_.minBattery) {
            return {SafetyAction::LAND, "battery low"};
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
        if (input.targetValid && input.now - input.targetStamp > config_.targetTimeout) {
            return {SafetyAction::HOLD, "target timeout"};
        }
        if (std::abs(input.state.orientation.toRotationMatrix()(2, 2))
            < std::cos(config_.maxTilt)) {
            return {SafetyAction::ABORT, "tilt limit"};
        }
        for (int i = 0; i < 4; ++ i) {
            if (input.state.jointPosition[i] < config_.jointMin[i] + config_.jointMargin
                || input.state.jointPosition[i] > config_.jointMax[i] - config_.jointMargin) {
                return {SafetyAction::ABORT, "joint limit"};
            }
        }
        if (input.clearance < config_.minClearance) {
            return {SafetyAction::ABORT, "clearance"};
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

    const SafetyConfig& config() const {
        return config_;
    }

private:
    SafetyConfig config_;
    int solverFailures_{0};
    int recoveryEpisodes_{0};
    bool solverTimeoutHold_{false};
    bool inRecovery_{false};
};

} // arc
