#pragma once

#include <base/iarc.h>
#include <manipulation/config/controller.h>
#include <manipulation/core/data.h>

namespace arc {

class HoverController {
public:
    HoverController(const HoverConfig& config, const Vec3d& gravity)
        : config_(config)
        , gravity_(gravity)
    {}
    WrenchCommand command(const UamState& state, double mass, double dt, const Vec3d* position) {
        if (!hasHeldJoint_) {
            heldJoint_ = state.jointPosition;
            hasHeldJoint_ = true;
        }
        WrenchCommand command;
        command.torque.setZero();
        command.joint = heldJoint_;
        command.gripper = state.gripper;
        command.force = hoverForce_(state, mass, position);
        if (state.orientation.coeffs().allFinite() && state.orientation.squaredNorm() > 1e-6 && command.force.norm() > 1e-6) {
            const Eigen::Quaterniond orientation = state.orientation.normalized();
            const Vec3d rpy = misc::rpyFromQuaternion(orientation);
            const Eigen::Quaterniond desired = misc::orientationFromForce(command.force, rpy[2]);
            Eigen::Quaterniond error = orientation.conjugate() * desired;
            if (error.w() < 0.0) {
                error.coeffs() *= -1.0;
            }
            const Vec3d attitudeErrorValue = 2.0 * error.vec();
            const Vec3d rate = state.angularVelocity;
            attitudeIntegral_ += config_.attitudeKi * error.vec() * dt;
            attitudeIntegral_ = attitudeIntegral_.cwiseMax(Vec3d::Constant(-config_.attitudeIntegralLimit)).cwiseMin(Vec3d::Constant(config_.attitudeIntegralLimit));
            command.torque = config_.attitudeGain * attitudeErrorValue + attitudeIntegral_ - config_.rateGain * rate;
        } else {
            attitudeIntegral_.setZero();
        }
        return command;
    }
    void markGoodPosition(const Vec3d& position) {
        lastGoodPosition_ = position;
        hasLastGood_ = true;
        hasHoverReference_ = false;
        hasHeldJoint_ = false;
    }
    void reset() {
        hasHoverReference_ = false;
        hoverPosition_.setZero();
        attitudeIntegral_.setZero();
        hasLastGood_ = false;
        lastGoodPosition_.setZero();
        hasHeldJoint_ = false;
        heldJoint_.setZero();
    }

private:
    Vec3d hoverForce_(const UamState& state, double mass, const Vec3d* position) {
        if (!state.position.allFinite() || !state.velocity.allFinite()) {
            return -mass * gravity_;
        }
        if (position != nullptr) {
            hoverPosition_ = *position;
            hasHoverReference_ = true;
        } else if (!hasHoverReference_) {
            hoverPosition_ = hasLastGood_ ? lastGoodPosition_ : state.position;
            hasHoverReference_ = true;
        }
        Vec3d acceleration = config_.positionGain * (hoverPosition_ - state.position) - config_.velocityGain * state.velocity;
        misc::clampNorm(acceleration, config_.maxAcceleration);
        return mass * (acceleration - gravity_);
    }

private:
    HoverConfig config_;
    Vec3d gravity_{Vec3d::Zero()};
    bool hasHoverReference_{false};
    Vec3d hoverPosition_{Vec3d::Zero()};
    Vec3d attitudeIntegral_{Vec3d::Zero()};
    bool hasLastGood_{false};
    Vec3d lastGoodPosition_{Vec3d::Zero()};
    bool hasHeldJoint_{false};
    Vec4d heldJoint_{Vec4d::Zero()};
};

} // arc
