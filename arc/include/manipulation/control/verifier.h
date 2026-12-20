#pragma once

#include <base/iarc.h>
#include <manipulation/config/tasks.h>
#include <manipulation/core/data.h>

namespace arc {

struct ObjectVerifierInput {
    double now{0.0};
    bool targetValid{false};
    Eigen::Isometry3d targetPose{Eigen::Isometry3d::Identity()};
    double gripperPosition{0.0};
    double gripperEffort{0.0};
};

class ObjectVerifier {
public:
    ObjectVerifier(const GripperConfig& gripper, const VerifyConfig& verify)
        : closedPosition_(gripper.closedPosition)
        , verify_(verify)
    {}

public:
    void reset() {
        hasReference_ = false;
        referenceObjectZ_ = 0.0;
        riseTime_ = 0.0;
        lastTime_ = 0.0;
        secured_ = false;
    }
    bool update(const ObjectVerifierInput& input) {
        if (!std::isfinite(input.now) || !std::isfinite(input.gripperPosition)
            || !std::isfinite(input.gripperEffort)
            || !input.targetPose.translation().allFinite()
            || !input.targetPose.linear().allFinite()
        ) {
            reset();
            return false;
        }
        if (input.gripperPosition > closedPosition_) {
            reset();
            return false;
        }
        const bool effortOk = input.gripperEffort >= verify_.minEffort;
        if (!input.targetValid) {
            reset();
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
        const double dtRaw = input.now - lastTime_;
        if (!std::isfinite(dtRaw) || dtRaw < 0.0) {
            reset();
            return false;
        }
        const double dt = dtRaw;
        lastTime_ = input.now;
        const double rise = objectZ - referenceObjectZ_;
        if (rise >= verify_.minObjectRise) {
            riseTime_ += dt;
        } else {
            riseTime_ = 0.0;
        }
        secured_ = riseTime_ >= verify_.stableDuration && (!verify_.requireEffort || effortOk);
        return secured_;
    }
    bool secured() const {
        return secured_;
    }

private:
    double closedPosition_;
    VerifyConfig verify_;
    bool hasReference_{false};
    double referenceObjectZ_{0.0};
    double riseTime_{0.0};
    double lastTime_{0.0};
    bool secured_{false};
};

} // arc
