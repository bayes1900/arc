#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>

namespace arc {

struct GraspMissionConfig {
    double targetStableDuration{0.3};
    double targetLostTimeout{0.5};
    double approachTimeout{10.0};
    double alignTimeout{5.0};
    double alignStableDuration{0.2};
    double closeTimeout{1.0};
    double liftDuration{1.0};
    double minLiftDuration{0.3};
    double verifyTimeout{1.5};
    double placeDuration{1.0};
    double retreatDuration{1.0};
    double liftHeight{0.05};
    int maxRetries{3};
    bool preGrasp{true};
    double gripperOpen{1.0};
    double gripperClosed{0.0};
    double gripperClosedPosition{0.01};
};

struct GraspMissionInput {
    double now{0.0};
    bool targetValid{false};
    double targetAge{0.0};
    bool aligned{false};
    bool objectSecured{false};
    bool mpcFault{false};
};

struct GraspMissionOutput {
    GraspState state{GraspState::IDLE};
    GraspResult result{GraspResult::NONE};
    int targetId{-1};
    double gripper{1.0};
    bool active{false};
    bool preGrasp{true};
    Vec3d eeOffset{Vec3d::Zero()};
    std::string detail;
};

class GraspMission {
public:
    explicit GraspMission(const GraspMissionConfig& config = GraspMissionConfig())
        : config_(config)
    {}

public:
    void start(int targetId, double now) {
        targetId_ = targetId;
        attempts_ = 0;
        result_ = GraspResult::NONE;
        graspVerified_ = false;
        detail_.clear();
        transition_(GraspState::SEARCH, now);
    }
    void abort(double now, GraspResult result = GraspResult::RETRYABLE, const std::string& detail = "") {
        result_ = result;
        detail_ = detail;
        transition_(GraspState::ABORT, now);
    }
    void retry(double now) {
        if (attempts_ >= config_.maxRetries) {
            abort(now, GraspResult::RETRYABLE, "retry limit reached");
            return;
        }
        ++ attempts_;
        result_ = GraspResult::RETRYABLE;
        detail_ = "retry";
        transition_(GraspState::SEARCH, now);
    }
    void reset(double now) {
        targetId_ = -1;
        attempts_ = 0;
        result_ = GraspResult::NONE;
        graspVerified_ = false;
        detail_.clear();
        transition_(GraspState::IDLE, now);
    }
    GraspMissionOutput tick(const GraspMissionInput& input) {
        if (input.mpcFault) {
            abort(input.now, GraspResult::FATAL, "mpc fault");
        }
        const double elapsed = input.now - stateStart_;

        switch (state_) {
            case GraspState::IDLE:
            case GraspState::DONE:
            case GraspState::ABORT:
            case GraspState::RECOVER: {
                break;
            }
            case GraspState::SEARCH: {
                if (input.targetValid) {
                    targetValidSince_ = input.now;
                    transition_(GraspState::TRACK, input.now);
                } else if (elapsed > config_.approachTimeout) {
                    abort(input.now, GraspResult::RETRYABLE, "target not found");
                }
                break;
            }
            case GraspState::TRACK: {
                if (!input.targetValid) {
                    transition_(GraspState::SEARCH, input.now);
                } else if (input.now - targetValidSince_ >= config_.targetStableDuration) {
                    transition_(GraspState::APPROACH_VISUAL, input.now);
                }
                break;
            }
            case GraspState::APPROACH_VISUAL: {
                if (!input.targetValid) {
                    if (input.targetAge > config_.targetLostTimeout) {
                        retry(input.now);
                    }
                } else if (input.aligned) {
                    transition_(GraspState::ALIGN, input.now);
                } else if (elapsed > config_.approachTimeout) {
                    retry(input.now);
                }
                break;
            }
            case GraspState::ALIGN: {
                if (!input.targetValid) {
                    alignedSince_ = -1.0;
                    if (input.targetAge > config_.targetLostTimeout) {
                        retry(input.now);
                    }
                } else if (input.aligned) {
                    if (alignedSince_ < 0.0) {
                        alignedSince_ = input.now;
                    }
                    if (input.now - alignedSince_ >= config_.alignStableDuration) {
                        transition_(GraspState::CLOSE, input.now);
                    }
                } else {
                    alignedSince_ = -1.0;
                    if (elapsed > config_.alignTimeout) {
                        retry(input.now);
                    }
                }
                break;
            }
            case GraspState::CLOSE: {
                if (elapsed >= config_.closeTimeout) {
                    transition_(GraspState::LIFT, input.now);
                }
                break;
            }
            case GraspState::LIFT: {
                if ((input.objectSecured && elapsed >= config_.minLiftDuration) || elapsed >= config_.liftDuration) {
                    transition_(GraspState::VERIFY, input.now);
                }
                break;
            }
            case GraspState::VERIFY: {
                if (input.objectSecured) {
                    graspVerified_ = true;
                    transition_(GraspState::PLACE, input.now);
                } else if (elapsed >= config_.verifyTimeout) {
                    retry(input.now);
                }
                break;
            }
            case GraspState::PLACE: {
                if (elapsed >= config_.placeDuration) {
                    transition_(GraspState::RETREAT, input.now);
                }
                break;
            }
            case GraspState::RETREAT: {
                if (elapsed >= config_.retreatDuration) {
                    if (!graspVerified_) {
                        abort(input.now, GraspResult::RETRYABLE, "grasp not verified");
                        break;
                    }
                    result_ = GraspResult::SUCCESS;
                    transition_(GraspState::DONE, input.now);
                }
                break;
            }
        }

        GraspMissionOutput output;
        output.state = state_;
        output.result = state_ == GraspState::DONE ? GraspResult::SUCCESS : result_;
        output.targetId = targetId_;
        output.detail = detail_;
        output.active = activeState_(state_);
        output.preGrasp = config_.preGrasp && (state_ == GraspState::SEARCH || state_ == GraspState::TRACK || state_ == GraspState::APPROACH_VISUAL);
        if (state_ == GraspState::CLOSE || state_ == GraspState::LIFT || state_ == GraspState::VERIFY || state_ == GraspState::PLACE) {
            output.gripper = config_.gripperClosed;
        } else {
            output.gripper = config_.gripperOpen;
        }
        if (state_ == GraspState::LIFT || state_ == GraspState::VERIFY) {
            output.eeOffset.z() = config_.liftHeight;
        } else if (state_ == GraspState::PLACE) {
            const double fraction = std::clamp(elapsed / std::max(config_.placeDuration, 1e-3), 0.0, 1.0);
            output.eeOffset.z() = config_.liftHeight * (1.0 - fraction);
        }
        return output;
    }
    GraspState state() const {
        return state_;
    }
    GraspResult result() const {
        return result_;
    }
    int attempts() const {
        return attempts_;
    }
    int targetId() const {
        return targetId_;
    }
    std::string detail() const {
        return detail_;
    }

private:
    static bool activeState_(GraspState state) {
        return state == GraspState::TRACK || state == GraspState::APPROACH_VISUAL
            || state == GraspState::ALIGN || state == GraspState::CLOSE
            || state == GraspState::LIFT || state == GraspState::VERIFY
            || state == GraspState::PLACE || state == GraspState::RETREAT;
    }
    void transition_(GraspState state, double now) {
        state_ = state;
        stateStart_ = now;
        alignedSince_ = -1.0;
    }

private:
    GraspMissionConfig config_;
    GraspState state_{GraspState::IDLE};
    GraspResult result_{GraspResult::NONE};
    int targetId_{-1};
    int attempts_{0};
    bool graspVerified_{false};
    double stateStart_{0.0};
    double alignedSince_{-1.0};
    double targetValidSince_{0.0};
    std::string detail_;
};

} // arc
