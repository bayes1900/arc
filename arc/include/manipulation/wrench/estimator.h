#pragma once

#include <base/iarc.h>
#include <manipulation/config/wrench.h>
#include <manipulation/core/data.h>

namespace arc {

struct WrenchImuSample {
    Vec3d specificForceBody{Vec3d::Zero()};
    Vec3d angularVelocityBody{Vec3d::Zero()};
    bool valid{false};
};

class WrenchEstimator {
public:
    WrenchEstimator(const WrenchConfig& config, double mass,
        const Vec3d& gravity)
        : config_(config)
        , inertia_(Mat3d::Identity())
        , mass_(std::isfinite(mass) ? mass : 0.0)
        , gravity_(gravity.allFinite() ? gravity : Vec3d::Zero())
    {}

    void setConfig(const WrenchConfig& config) {
        if (sameConfig_(config, config_)) {
            return;
        }
        config_ = config;
        reset();
    }
    void setModelParameters(double mass, const Vec3d& gravity) {
        const double safeMass = std::isfinite(mass) ? mass : 0.0;
        const Vec3d safeGravity = gravity.allFinite() ? gravity : Vec3d::Zero();
        if (safeMass == mass_ && safeGravity.isApprox(gravity_, 1e-12)) {
            return;
        }
        mass_ = safeMass;
        gravity_ = safeGravity;
        reset();
    }
    void setParams(const WrenchConfig& config, double mass, const Vec3d& gravity) {
        setConfig(config);
        setModelParameters(mass, gravity);
    }
    void setInertia(const Vec3d& inertia) {
        if (!inertia.allFinite() || !(inertia.array() > 0.0).all()) {
            return;
        }
        Mat3d matrix = Mat3d::Zero();
        matrix.diagonal() = inertia;
        setInertia(matrix);
    }
    void setInertia(const Mat3d& inertia) {
        if (!misc::isSymmetricPositiveDefinite(inertia)) {
            return;
        }
        inertia_ = inertia;
    }
    const Vec3d& rawForce() const {
        return rawForce_;
    }
    const Vec3d& rawTorque() const {
        return rawTorque_;
    }
    bool rawValid() const {
        return rawValid_;
    }
    void reset() {
        state_ = State::STOPPED;
        hasPrevious_ = false;
        previousVelocity_.setZero();
        previousAngularVelocity_.setZero();
        clearFilters_();
        forceOffset_.setZero();
        torqueOffset_.setZero();
        rawForce_.setZero();
        rawTorque_.setZero();
        rawValid_ = false;
        forceSum_.setZero();
        torqueSum_.setZero();
        calibSamples_ = 0;
        calibTime_ = 0.0;
        hasLastOutput_ = false;
        lastForce_.setZero();
        lastTorque_.setZero();
    }
    WrenchEstimate update(
        const UamState& state,
        const WrenchCommand& command,
        double dt,
        bool allowCalibration,
        const Vec3d& armTorqueBody=Vec3d::Zero(),
        const WrenchImuSample* imu=nullptr
    ) {
        WrenchEstimate estimate;
        if (!config_.enabled || !std::isfinite(dt) || !(dt > 0.0)
            || !state.velocity.allFinite()
            || !state.angularVelocity.allFinite() || !command.force.allFinite()
            || !command.torque.allFinite() || !armTorqueBody.allFinite()) {
            reset();
            return estimate;
        }
        const bool orientationValid = state.orientation.coeffs().allFinite()
            && state.orientation.squaredNorm() > 1e-9;
        const bool imuValid = imu != nullptr && imu->valid && orientationValid
            && imu->specificForceBody.allFinite() && imu->angularVelocityBody.allFinite();
        if (!hasPrevious_) {
            previousVelocity_ = state.velocity;
            previousAngularVelocity_ = state.angularVelocity;
            if (imuValid) {
                previousImuGyro_ = imu->angularVelocityBody;
                hasPreviousImuGyro_ = true;
            } else {
                hasPreviousImuGyro_ = false;
            }
            lastImuValid_ = imuValid;
            hasPrevious_ = true;
            return estimate;
        }
        const bool imuSwitched = imuValid != lastImuValid_;
        lastImuValid_ = imuValid;

        Vec3d forceRaw;
        Vec3d torqueRaw;
        if (imuValid) {
            const Mat3d rotation = state.orientation.normalized().toRotationMatrix();
            Vec3d angularAccelerationRaw = Vec3d::Zero();
            if (imuSwitched) {
                filteredSpecificForceBody_ = imu->specificForceBody;
                filteredAngularVelocity_ = imu->angularVelocityBody;
                filteredAngularAcceleration_.setZero();
                previousImuGyro_ = imu->angularVelocityBody;
                hasPreviousImuGyro_ = true;
            } else {
                filteredSpecificForceBody_ = lowPass_(
                    filteredSpecificForceBody_, imu->specificForceBody, dt, config_.velocityFilterTau);
                filteredAngularVelocity_ = lowPass_(
                    filteredAngularVelocity_, imu->angularVelocityBody, dt, config_.velocityFilterTau);
                if (hasPreviousImuGyro_) {
                    angularAccelerationRaw = (imu->angularVelocityBody - previousImuGyro_) / dt;
                }
                previousImuGyro_ = imu->angularVelocityBody;
                hasPreviousImuGyro_ = true;
                filteredAngularAcceleration_ = lowPass_(
                    filteredAngularAcceleration_, angularAccelerationRaw, dt, config_.velocityFilterTau);
            }
            forceRaw = rotation * (mass_ * filteredSpecificForceBody_) - command.force;
            torqueRaw = inertialTorque_(filteredAngularVelocity_, filteredAngularAcceleration_)
                - command.torque - armTorqueBody;
        } else {
            hasPreviousImuGyro_ = false;
            const Vec3d acceleration = (state.velocity - previousVelocity_) / dt;
            const Vec3d angularAcceleration = (state.angularVelocity - previousAngularVelocity_) / dt;
            if (imuSwitched) {
                filteredAngularVelocity_ = state.angularVelocity;
                filteredAcceleration_ = acceleration;
                filteredAngularAcceleration_ = angularAcceleration;
            } else {
                filteredAngularVelocity_ = lowPass_(
                    filteredAngularVelocity_, state.angularVelocity, dt, config_.velocityFilterTau);
                filteredAcceleration_ = lowPass_(
                    filteredAcceleration_, acceleration, dt, config_.velocityFilterTau);
                filteredAngularAcceleration_ = lowPass_(
                    filteredAngularAcceleration_, angularAcceleration, dt, config_.velocityFilterTau);
            }
            forceRaw = mass_ * (filteredAcceleration_ - gravity_) - command.force;
            torqueRaw = inertialTorque_(filteredAngularVelocity_, filteredAngularAcceleration_)
                - command.torque - armTorqueBody;
        }
        rawForce_ = forceRaw;
        rawTorque_ = torqueRaw;
        rawValid_ = true;
        filteredForce_ = lowPass_(filteredForce_, forceRaw, dt, config_.forceFilterTau);
        filteredTorque_ = lowPass_(filteredTorque_, torqueRaw, dt, config_.torqueFilterTau);

        const bool stable = state.velocity.norm() < config_.calibMaxLinearSpeed
            && state.angularVelocity.norm() < config_.calibMaxAngularSpeed;

        switch (state_) {
            case State::STOPPED: {
                if (allowCalibration && stable) {
                    state_ = State::CALIBRATING;
                    calibTime_ = 0.0;
                    calibSamples_ = 0;
                    forceSum_.setZero();
                    torqueSum_.setZero();
                    forceOffset_.setZero();
                    torqueOffset_.setZero();
                    filteredForce_ = forceRaw;
                    filteredTorque_ = torqueRaw;
                }
                break;
            }
            case State::CALIBRATING: {
                if (!allowCalibration || !stable) {
                    state_ = State::STOPPED;
                    forceOffset_.setZero();
                    torqueOffset_.setZero();
                    forceSum_.setZero();
                    torqueSum_.setZero();
                    calibSamples_ = 0;
                    calibTime_ = 0.0;
                    clearFilters_();
                    break;
                }
                ++ calibSamples_;
                calibTime_ += dt;
                forceSum_ += filteredForce_;
                torqueSum_ += filteredTorque_;
                if (calibTime_ >= config_.calibDuration) {
                    forceOffset_ = forceSum_ / static_cast<double>(calibSamples_);
                    torqueOffset_ = torqueSum_ / static_cast<double>(calibSamples_);
                    state_ = State::RUNNING;
                    hasLastOutput_ = false;
                    lastForce_.setZero();
                    lastTorque_.setZero();
                }
                break;
            }
            case State::RUNNING: {
                Vec3d force = filteredForce_ - forceOffset_;
                Vec3d torque = filteredTorque_ - torqueOffset_;
                force = applyGate_(force, config_.forceThreshold, config_.forceSteepness);
                torque = applyGate_(torque, config_.torqueThreshold, config_.torqueSteepness);
                force = clamp_(force, config_.forceLimit);
                torque = clamp_(torque, config_.torqueLimit);
                if (hasLastOutput_) {
                    force = rateLimit_(force, lastForce_, dt, config_.forceRateLimit);
                    torque = rateLimit_(torque, lastTorque_, dt, config_.torqueRateLimit);
                }
                lastForce_ = force;
                lastTorque_ = torque;
                hasLastOutput_ = true;
                estimate.forceWorld = force;
                estimate.torqueBody = torque;
                estimate.valid = true;
                break;
            }
        }

        previousVelocity_ = state.velocity;
        previousAngularVelocity_ = state.angularVelocity;
        return estimate;
    }
    bool running() const {
        return state_ == State::RUNNING;
    }
    bool calibrating() const {
        return state_ == State::CALIBRATING;
    }

private:
    enum class State : uint8_t {
        STOPPED = 0,
        CALIBRATING = 1,
        RUNNING = 2,
    };
    static bool sameConfig_(const WrenchConfig& first, const WrenchConfig& second) {
        return first.enabled == second.enabled
            && first.velocityFilterTau == second.velocityFilterTau
            && first.forceFilterTau == second.forceFilterTau
            && first.torqueFilterTau == second.torqueFilterTau
            && first.calibDuration == second.calibDuration
            && first.calibMaxLinearSpeed == second.calibMaxLinearSpeed
            && first.calibMaxAngularSpeed == second.calibMaxAngularSpeed
            && first.forceThreshold == second.forceThreshold
            && first.torqueThreshold == second.torqueThreshold
            && first.forceSteepness == second.forceSteepness
            && first.torqueSteepness == second.torqueSteepness
            && first.forceLimit == second.forceLimit
            && first.torqueLimit == second.torqueLimit
            && first.forceRateLimit == second.forceRateLimit
            && first.torqueRateLimit == second.torqueRateLimit;
    }
    Vec3d inertialTorque_(const Vec3d& angularVelocity, const Vec3d& angularAcceleration) const {
        return inertia_ * angularAcceleration
            + angularVelocity.cross(inertia_ * angularVelocity);
    }
    void clearFilters_() {
        filteredAcceleration_.setZero();
        filteredAngularAcceleration_.setZero();
        filteredSpecificForceBody_.setZero();
        filteredAngularVelocity_.setZero();
        previousImuGyro_.setZero();
        hasPreviousImuGyro_ = false;
        filteredForce_.setZero();
        filteredTorque_.setZero();
        lastImuValid_ = false;
    }
    static Vec3d lowPass_(const Vec3d& previous, const Vec3d& raw, double dt, double tau) {
        if (!(tau > 0.0)) {
            return raw;
        }
        const double alpha = dt / (tau + dt);
        return previous + alpha * (raw - previous);
    }
    static Vec3d applyGate_(const Vec3d& value, double threshold, double steepness) {
        if (!(threshold > 0.0)) {
            return value;
        }
        Vec3d gated;
        for (int i = 0; i < 3; ++ i) {
            const double magnitude = std::abs(value[i]);
            const double gate = 1.0 / (1.0 + std::exp(-steepness * (magnitude - threshold)));
            gated[i] = value[i] * gate;
        }
        return gated;
    }
    static Vec3d clamp_(const Vec3d& value, double limit) {
        if (limit < 0.0) {
            return value;
        }
        const double bound = std::max(0.0, limit);
        return value.cwiseMax(Vec3d::Constant(-bound)).cwiseMin(Vec3d::Constant(bound));
    }
    static Vec3d rateLimit_(const Vec3d& value, const Vec3d& previous, double dt, double maxRate) {
        if (maxRate < 0.0) {
            return value;
        }
        const double maxStep = std::max(0.0, maxRate) * dt;
        Vec3d result = previous;
        for (int i = 0; i < 3; ++ i) {
            const double delta = std::clamp(value[i] - previous[i], -maxStep, maxStep);
            result[i] = previous[i] + delta;
        }
        return result;
    }

    WrenchConfig config_;
    Mat3d inertia_;
    double mass_;
    Vec3d gravity_;
    State state_{State::STOPPED};
    bool hasPrevious_{false};
    Vec3d previousVelocity_{Vec3d::Zero()};
    Vec3d previousAngularVelocity_{Vec3d::Zero()};
    Vec3d filteredAcceleration_{Vec3d::Zero()};
    Vec3d filteredAngularAcceleration_{Vec3d::Zero()};
    Vec3d filteredSpecificForceBody_{Vec3d::Zero()};
    Vec3d filteredAngularVelocity_{Vec3d::Zero()};
    Vec3d previousImuGyro_{Vec3d::Zero()};
    bool hasPreviousImuGyro_{false};
    bool lastImuValid_{false};
    Vec3d rawForce_{Vec3d::Zero()};
    Vec3d rawTorque_{Vec3d::Zero()};
    bool rawValid_{false};
    Vec3d filteredForce_{Vec3d::Zero()};
    Vec3d filteredTorque_{Vec3d::Zero()};
    Vec3d forceOffset_{Vec3d::Zero()};
    Vec3d torqueOffset_{Vec3d::Zero()};
    Vec3d forceSum_{Vec3d::Zero()};
    Vec3d torqueSum_{Vec3d::Zero()};
    int calibSamples_{0};
    double calibTime_{0.0};
    bool hasLastOutput_{false};
    Vec3d lastForce_{Vec3d::Zero()};
    Vec3d lastTorque_{Vec3d::Zero()};
};

} // arc
