#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>

namespace arc {

struct WrenchEstimatorParams {
    bool enabled{false};
    double mass{4.4069};
    Vec3d gravity{0.0, 0.0, -9.81};
    Vec3d inertia{0.07511, 0.09237, 0.12653};
    double velocityFilterTau{0.04};
    double forceFilterTau{0.08};
    double torqueFilterTau{0.12};
    double calibDuration{1.0};
    double calibMaxLinearSpeed{0.05};
    double calibMaxAngularSpeed{0.2};
    double forceThreshold{0.3};
    double torqueThreshold{0.03};
    double forceSteepness{2.0};
    double torqueSteepness{2.0};
    double forceLimit{10.0};
    double torqueLimit{2.0};
    double forceRateLimit{20.0};
    double torqueRateLimit{5.0};
};

class WrenchEstimator {
public:
    explicit WrenchEstimator(const WrenchEstimatorParams& params = WrenchEstimatorParams())
        : params_(params)
    {}

    void setParams(const WrenchEstimatorParams& params) {
        params_ = params;
    }
    const WrenchEstimatorParams& params() const {
        return params_;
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
        previous_ = UamState();
        filteredAcceleration_.setZero();
        filteredAngularAcceleration_.setZero();
        filteredForce_.setZero();
        filteredTorque_.setZero();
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
    WrenchEstimate update(const UamState& state, const UamCommand& command, double dt, bool allowCalibration) {
        WrenchEstimate estimate;
        estimate.stamp = state.stamp;
        if (!params_.enabled || !(dt > 0.0) || !state.velocity.allFinite()
            || !state.angularVelocity.allFinite() || !command.force.allFinite()
            || !command.torque.allFinite()) {
            hasPrevious_ = false;
            state_ = State::STOPPED;
            rawValid_ = false;
            return estimate;
        }
        if (!hasPrevious_) {
            previous_ = state;
            hasPrevious_ = true;
            return estimate;
        }

        const Vec3d acceleration = (state.velocity - previous_.velocity) / dt;
        const Vec3d angularAcceleration = (state.angularVelocity - previous_.angularVelocity) / dt;
        filteredAcceleration_ = lowPass_(filteredAcceleration_, acceleration, dt, params_.velocityFilterTau);
        filteredAngularAcceleration_ = lowPass_(filteredAngularAcceleration_, angularAcceleration, dt, params_.velocityFilterTau);

        const Vec3d forceRaw = params_.mass * (filteredAcceleration_ - params_.gravity) - command.force;
        const Vec3d torqueRaw = params_.inertia.cwiseProduct(filteredAngularAcceleration_)
            + state.angularVelocity.cross(params_.inertia.cwiseProduct(state.angularVelocity)) - command.torque;
        rawForce_ = forceRaw;
        rawTorque_ = torqueRaw;
        rawValid_ = true;
        filteredForce_ = lowPass_(filteredForce_, forceRaw, dt, params_.forceFilterTau);
        filteredTorque_ = lowPass_(filteredTorque_, torqueRaw, dt, params_.torqueFilterTau);

        const bool stable = state.velocity.norm() < params_.calibMaxLinearSpeed && state.angularVelocity.norm() < params_.calibMaxAngularSpeed;

        switch (state_) {
            case State::STOPPED: {
                if (allowCalibration && stable) {
                    state_ = State::CALIBRATING;
                    calibTime_ = 0.0;
                    calibSamples_ = 0;
                    forceSum_.setZero();
                    torqueSum_.setZero();
                }
                break;
            }
            case State::CALIBRATING: {
                if (!stable) {
                    state_ = State::STOPPED;
                    break;
                }
                forceSum_ += filteredForce_;
                torqueSum_ += filteredTorque_;
                ++ calibSamples_;
                calibTime_ += dt;
                if (calibTime_ >= params_.calibDuration) {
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
                force = applyGate_(force, params_.forceThreshold, params_.forceSteepness);
                torque = applyGate_(torque, params_.torqueThreshold, params_.torqueSteepness);
                force = clamp_(force, params_.forceLimit);
                torque = clamp_(torque, params_.torqueLimit);
                if (hasLastOutput_) {
                    force = rateLimit_(force, lastForce_, dt, params_.forceRateLimit);
                    torque = rateLimit_(torque, lastTorque_, dt, params_.torqueRateLimit);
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

        previous_ = state;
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
        if (!(limit > 0.0)) {
            return value;
        }
        return value.cwiseMax(Vec3d::Constant(-limit)).cwiseMin(Vec3d::Constant(limit));
    }
    static Vec3d rateLimit_(const Vec3d& value, const Vec3d& previous, double dt, double maxRate) {
        if (!(maxRate > 0.0)) {
            return value;
        }
        const double maxStep = maxRate * dt;
        Vec3d result = previous;
        for (int i = 0; i < 3; ++ i) {
            const double delta = std::clamp(value[i] - previous[i], -maxStep, maxStep);
            result[i] = previous[i] + delta;
        }
        return result;
    }

    WrenchEstimatorParams params_;
    State state_{State::STOPPED};
    bool hasPrevious_{false};
    UamState previous_;
    Vec3d filteredAcceleration_{Vec3d::Zero()};
    Vec3d filteredAngularAcceleration_{Vec3d::Zero()};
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