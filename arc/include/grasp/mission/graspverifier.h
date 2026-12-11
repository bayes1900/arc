#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <base/misc.h>

namespace arc {

struct GraspVerifierConfig {
    double closedPosition{0.01};
    double stableDuration{0.5};
    double minEffort{0.0};
    bool requireEffort{false};
    double minObjectRise{0.08};
};

struct GraspVerifierInput {
    double now{0.0};
    bool targetValid{false};
    Eigen::Isometry3d targetPose{Eigen::Isometry3d::Identity()};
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
    }

    bool update(const GraspVerifierInput& input) {
        if (input.gripperPosition > config_.closedPosition) {
            reset();
            return false;
        }

        effortOk_ = input.gripperEffort >= config_.minEffort;
        if (!input.targetValid) {
            secured_ = false;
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
        return secured_;
    }

    bool secured() const {
        return secured_;
    }

private:
    GraspVerifierConfig config_;
    bool hasReference_{false};
    double referenceObjectZ_{0.0};
    double riseTime_{0.0};
    double lastTime_{0.0};
    bool secured_{false};
    bool effortOk_{false};
};

} // arc
