#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspdef.h>

namespace arc {

class DroneTorqueObserver {
public:
    DroneTorqueObserver(
        const Vec3d& inertia,
        double dt,
        double cutoffFreq = 0.5,
        double torqueLimit = 8.0,
        double angAccelLimit = 200.0
    )
        : inertia_(inertia.cwiseMax(Vec3d::Constant(1e-6)))
        , dt_(std::max(dt, 1e-4))
        , alpha_(1.0 - std::exp(-2.0 * GRASP_PI * cutoffFreq * dt_))
        , torqueLimit_(std::max(0.0, torqueLimit))
        , angAccelLimit_(std::max(0.0, angAccelLimit))
    {}

    void reset() {
        hasPrev_ = false;
        hasFilter_ = false;
        prevAngVel_.setZero();
        filtered_.setZero();
        distTorque_.setZero();
    }

    Vec3d update(const Vec3d& angVelBody, const Vec3d& appliedTorqueBody) {
        if (!hasPrev_) {
            prevAngVel_ = angVelBody;
            hasPrev_ = true;
            return Vec3d::Zero();
        }
        const Vec3d actualAngAcc = (angVelBody - prevAngVel_) / dt_;
        const Vec3d nominalAngAcc = appliedTorqueBody.cwiseQuotient(inertia_);
        Vec3d distAngAcc = actualAngAcc - nominalAngAcc;
        for (int i = 0; i < 3; ++ i) {
            distAngAcc[i] = std::clamp(
                distAngAcc[i], -angAccelLimit_, angAccelLimit_);
        }
        if (!hasFilter_) {
            filtered_ = distAngAcc;
            hasFilter_ = true;
        } else {
            filtered_ += alpha_ * (distAngAcc - filtered_);
        }
        distTorque_ = -inertia_.cwiseProduct(filtered_);
        for (int i = 0; i < 3; ++ i) {
            distTorque_[i] = std::clamp(
                distTorque_[i], -torqueLimit_, torqueLimit_);
        }
        prevAngVel_ = angVelBody;
        return distTorque_;
    }

    const Vec3d& disturbance() const {
        return distTorque_;
    }

private:
    Vec3d inertia_;
    double dt_;
    double alpha_;
    double torqueLimit_;
    double angAccelLimit_;
    bool hasPrev_{false};
    bool hasFilter_{false};
    Vec3d prevAngVel_{Vec3d::Zero()};
    Vec3d filtered_{Vec3d::Zero()};
    Vec3d distTorque_{Vec3d::Zero()};
};

} // namespace arc
