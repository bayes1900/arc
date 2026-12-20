#pragma once

#include <base/iarc.h>
#include <manipulation/config/controller.h>
#include <manipulation/core/data.h>

namespace arc {

class HoverController {
public:
    HoverController(const HoverConfig& config, const Vec3d& gravity, double maxTorque)
        : config_(config)
        , gravity_(gravity)
        , maxTorque_(maxTorque)
    {}
    WrenchCommand command(const UamState& state, double mass, double dt, const Vec3d* position) {
        WrenchCommand command;
        command.torque.setZero();
        command.joint = state.jointPosition.allFinite() ? state.jointPosition : Vec4d::Zero();
        command.gripper = std::isfinite(state.gripper) ? state.gripper : 1.0;
        command.force = hoverForce_(state, mass, position);
        if (state.orientation.coeffs().allFinite()
            && state.orientation.squaredNorm() > 1e-6
            && command.force.allFinite() && command.force.norm() > 1e-6) {
            const Eigen::Quaterniond orientation = state.orientation.normalized();
            const Vec3d rpy = misc::rpyFromQuaternion(orientation);
            const Eigen::Quaterniond desired = orientationFromForce_(command.force, rpy[2]);
            Eigen::Quaterniond error = orientation.conjugate() * desired;
            if (error.w() < 0.0) {
                error.coeffs() *= -1.0;
            }
            const Vec3d attitudeErrorValue = 2.0 * error.vec();
            const Vec3d rate = state.angularVelocity.allFinite() ? state.angularVelocity : Vec3d::Zero();
            const double step = std::isfinite(dt) && dt > 0.0 ? dt : 0.0;
            attitudeIntegral_ += config_.attitudeKi * error.vec() * step;
            attitudeIntegral_ = attitudeIntegral_.cwiseMax(Vec3d::Constant(-config_.attitudeIntegralLimit)).cwiseMin(Vec3d::Constant(config_.attitudeIntegralLimit));
            if (!attitudeIntegral_.allFinite()) {
                attitudeIntegral_.setZero();
            }
            command.torque = config_.attitudeGain * attitudeErrorValue + attitudeIntegral_ - config_.rateGain * rate;
        } else {
            attitudeIntegral_.setZero();
        }
        const double torqueLimit = std::max(0.0, maxTorque_);
        command.torque = command.torque.cwiseMax(Vec3d::Constant(-torqueLimit)).cwiseMin(Vec3d::Constant(torqueLimit));
        return command;
    }
    void markGoodPosition(const Vec3d& position) {
        lastGoodPosition_ = position;
        hasLastGood_ = true;
        hasHoverReference_ = false;
    }
    void reset() {
        hasHoverReference_ = false;
        hoverPosition_.setZero();
        attitudeIntegral_.setZero();
        hasLastGood_ = false;
        lastGoodPosition_.setZero();
    }

private:
    static Eigen::Quaterniond orientationFromForce_(const Vec3d& forceWorld, double yaw) {
        if (!forceWorld.allFinite() || forceWorld.norm() < 1e-6) {
            return Eigen::Quaterniond::Identity();
        }
        const Vec3d bodyZ = forceWorld.normalized();
        Vec3d bodyY = bodyZ.cross(Vec3d(std::cos(yaw), std::sin(yaw), 0.0));
        double yNorm = bodyY.norm();
        if (!std::isfinite(yNorm) || yNorm < 1e-6) {
            const Vec3d reference = std::abs(bodyZ.x()) < 0.9 ? Vec3d::UnitX() : Vec3d::UnitY();
            bodyY = bodyZ.cross(reference);
            yNorm = bodyY.norm();
        }
        if (!std::isfinite(yNorm) || yNorm < 1e-9) {
            return Eigen::Quaterniond::Identity();
        }
        bodyY /= yNorm;
        const Vec3d bodyX = bodyY.cross(bodyZ);
        const double xNorm = bodyX.norm();
        if (!std::isfinite(xNorm) || xNorm < 1e-9) {
            return Eigen::Quaterniond::Identity();
        }
        Mat3d rotation;
        rotation.col(0) = bodyX / xNorm;
        rotation.col(1) = bodyY;
        rotation.col(2) = bodyZ;
        return Eigen::Quaterniond(rotation).normalized();
    }
    Vec3d hoverForce_(const UamState& state, double mass, const Vec3d* position) {
        if (!state.position.allFinite() || !state.velocity.allFinite()) {
            return -mass * gravity_;
        }
        if (position != nullptr && position->allFinite()) {
            hoverPosition_ = *position;
            hasHoverReference_ = true;
        } else if (!hasHoverReference_) {
            hoverPosition_ = hasLastGood_ ? lastGoodPosition_ : state.position;
            hasHoverReference_ = true;
        }
        Vec3d acceleration = config_.positionGain * (hoverPosition_ - state.position) - config_.velocityGain * state.velocity;
        misc::clampNorm(acceleration, std::max(0.0, config_.maxAcceleration));
        return mass * (acceleration - gravity_);
    }

private:
    HoverConfig config_;
    Vec3d gravity_{Vec3d::Zero()};
    double maxTorque_;
    bool hasHoverReference_{false};
    Vec3d hoverPosition_{Vec3d::Zero()};
    Vec3d attitudeIntegral_{Vec3d::Zero()};
    bool hasLastGood_{false};
    Vec3d lastGoodPosition_{Vec3d::Zero()};
};

} // arc
