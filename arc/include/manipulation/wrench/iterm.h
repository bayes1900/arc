#pragma once

#include <base/iarc.h>
#include <manipulation/config/mpc.h>

namespace arc {

class WrenchIntegralTerm {
public:
    WrenchIntegralTerm(const MpcIntegralConfig& config)
        : config_(config)
    {}
    void reset() {
        integralForce_.setZero();
        integralTorque_.setZero();
        lastForceError_.setZero();
        lastTorqueError_.setZero();
        forceWorld_.setZero();
        torqueBody_.setZero();
    }
    void update(
        const Vec3d& targetPosition,
        const Eigen::Quaterniond& targetOrientation,
        const Vec3d& position,
        const Eigen::Quaterniond& orientation,
        double dt
    ) {
        if (!config_.enabled) {
            return;
        }
        if (!std::isfinite(dt) || !(dt > 0.0)
            || !targetPosition.allFinite() || !position.allFinite()
            || !targetOrientation.coeffs().allFinite() || !orientation.coeffs().allFinite()
            || targetOrientation.squaredNorm() < 1e-9 || orientation.squaredNorm() < 1e-9
        ) {
            reset();
            return;
        }
        const Eigen::Quaterniond target = targetOrientation.normalized();
        const Eigen::Quaterniond current = orientation.normalized();
        const Eigen::Quaterniond error = target.conjugate() * current;
        const double sign = error.w() > 0.0 ? 1.0 : -1.0;
        const Vec3d forceError = position - targetPosition;
        const Vec3d torqueError = sign * error.vec();
        updateAxis_(forceError, dt, config_.forceGain, config_.forceLimit, lastForceError_, integralForce_, forceWorld_);
        updateAxis_(torqueError, dt, config_.torqueGain, config_.torqueLimit, lastTorqueError_, integralTorque_, torqueBody_);
    }
    const Vec3d& forceWorld() const {
        return forceWorld_;
    }
    const Vec3d& torqueBody() const {
        return torqueBody_;
    }

private:
    static void updateAxis_(
        const Vec3d& error,
        double dt,
        const Vec3d& gains,
        const Vec3d& limits,
        Vec3d& lastError,
        Vec3d& integral,
        Vec3d& output
    ) {
        for (int axis = 0; axis < 3; ++ axis) {
            const double gain = gains[axis];
            if (!(gain > 0.0)) {
                integral[axis] = 0.0;
                output[axis] = 0.0;
                continue;
            }
            integral[axis] += 0.5 * dt * (error[axis] + lastError[axis]);
            const double bound = std::max(0.0, limits[axis]);
            const double clipped = std::clamp(gain * integral[axis], -bound, bound);
            integral[axis] = clipped / gain;
            output[axis] = clipped;
            lastError[axis] = error[axis];
        }
        if (!integral.allFinite() || !output.allFinite()) {
            integral.setZero();
            lastError.setZero();
            output.setZero();
        }
    }

    MpcIntegralConfig config_;
    Vec3d integralForce_{Vec3d::Zero()};
    Vec3d integralTorque_{Vec3d::Zero()};
    Vec3d lastForceError_{Vec3d::Zero()};
    Vec3d lastTorqueError_{Vec3d::Zero()};
    Vec3d forceWorld_{Vec3d::Zero()};
    Vec3d torqueBody_{Vec3d::Zero()};
};

} // arc
