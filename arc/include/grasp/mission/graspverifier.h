#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>

namespace arc {

struct GraspVerifierConfig {
    double closedPosition{0.01};
    double positionTolerance{0.02};
    double rotationTolerance{0.1};
    double stableDuration{0.2};
    double minEffort{0.0};
    bool requireVision{true};
    bool requireEffort{false};
    double minObjectRise{0.02};
};

struct GraspVerifierInput {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double now{0.0};
    bool targetValid{false};
    Eigen::Isometry3d targetPose{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d eePose{Eigen::Isometry3d::Identity()};
    double gripperPosition{0.0};
    double gripperEffort{0.0};
};

class GraspVerifier {
public:
    explicit GraspVerifier(const GraspVerifierConfig& config = GraspVerifierConfig())
        : config_(config)
    {}

    void reset() {
        hasReference_ = false;
        referenceObjectZ_ = 0.0;
        riseTime_ = 0.0;
        lastTime_ = 0.0;
        secured_ = false;
        effortOk_ = false;
        reason_ = "";
    }

    bool update(const GraspVerifierInput& input) {
        if (input.gripperPosition > config_.closedPosition) {
            reset();
            reason_ = "gripper open";
            return false;
        }

        effortOk_ = input.gripperEffort >= config_.minEffort;
        if (!input.targetValid) {
            secured_ = false;
            reason_ = "target invalid";
            lastTime_ = input.now;
            return false;
        }

        const double objectZ = input.targetPose.translation().z();
        if (!hasReference_) {
            referenceObjectZ_ = objectZ;
            hasReference_ = true;
            riseTime_ = 0.0;
            lastTime_ = input.now;
            secured_ = false;
            reason_ = "reference captured";
            return false;
        }

        const double dt = std::max(0.0, input.now - lastTime_);
        lastTime_ = input.now;
        const double rise = objectZ - referenceObjectZ_;
        if (rise >= config_.minObjectRise) {
            riseTime_ += dt;
        } else {
            riseTime_ = 0.0;
        }

        secured_ = riseTime_ >= config_.stableDuration
            && (!config_.requireEffort || effortOk_);
        reason_ = secured_ ? "object lifted" : "verifying rise";
        return secured_;
    }

    bool secured() const {
        return secured_;
    }

    const std::string& reason() const {
        return reason_;
    }

    const GraspVerifierConfig& config() const {
        return config_;
    }

private:
    GraspVerifierConfig config_;
    bool hasReference_{false};
    double referenceObjectZ_{0.0};
    double riseTime_{0.0};
    double lastTime_{0.0};
    bool secured_{false};
    bool effortOk_{false};
    std::string reason_;
};

} // arc
