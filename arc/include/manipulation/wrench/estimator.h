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

struct WrenchModel {
    double mass{0.0};
    Vec3d gravity{Vec3d::Zero()};
    Mat3d inertia{Mat3d::Identity()};
};

class WrenchEstimator {
public:
    WrenchEstimator(const WrenchConfig& config, const WrenchModel& model)
        : config_(config)
        , model_(model)
    {}

public:
    void setModel(const WrenchModel& model) {
        const bool resetNeeded = model.mass != model_.mass || !model.gravity.isApprox(model_.gravity, 1e-12);
        model_ = model;
        if (resetNeeded) {
            reset();
        }
    }
    const Vec3d& rawForce() const {
        return raw_.forceWorld;
    }
    const Vec3d& rawTorque() const {
        return raw_.torqueBody;
    }
    bool rawValid() const {
        return raw_.valid;
    }
    void reset() {
        state_ = State::STOPPED;
        hasPrevious_ = false;
        previousVelocity_.setZero();
        previousAngularVelocity_.setZero();
        clearMotionFilters_();
        filteredForce_.setZero();
        filteredTorque_.setZero();
        resetCalibration_();
        raw_ = WrenchEstimate();
        resetOutput_();
    }

public:
    WrenchEstimate update(const UamState& state, const WrenchCommand& command, double dt, bool allowCalibration, const Vec3d& armTorqueBody=Vec3d::Zero(), const WrenchImuSample& imu=WrenchImuSample()) {
        WrenchEstimate estimate;
        if (!config_.enabled) {
            reset();
            return estimate;
        }
        const bool imuValid = imu.valid && state.orientation.coeffs().allFinite() && state.orientation.squaredNorm() > 1e-9;
        if (!hasPrevious_) {
            previousVelocity_ = state.velocity;
            previousAngularVelocity_ = state.angularVelocity;
            if (imuValid) {
                previousImuGyro_ = imu.angularVelocityBody;
            }
            lastImuValid_ = imuValid;
            hasPrevious_ = true;
            return estimate;
        }
        const bool sourceChanged = imuValid != lastImuValid_;
        lastImuValid_ = imuValid;
        if (imuValid) {
            updateImuFilters_(imu, dt, sourceChanged);
        } else {
            updateStateFilters_(state, dt, sourceChanged);
        }
        const Vec3d forceRaw = computeRawForce_(state, command, imuValid);
        const Vec3d torqueRaw = inertialTorque_(filteredAngularVelocity_, filteredAngularAcceleration_) - command.torque - armTorqueBody;
        raw_.forceWorld = forceRaw;
        raw_.torqueBody = torqueRaw;
        raw_.valid = true;
        estimate = updateState_(state, forceRaw, torqueRaw, dt, allowCalibration);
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
    Vec3d inertialTorque_(const Vec3d& angularVelocity, const Vec3d& angularAcceleration) const {
        return model_.inertia * angularAcceleration + angularVelocity.cross(model_.inertia * angularVelocity);
    }
    Vec3d computeRawForce_(const UamState& state, const WrenchCommand& command, bool imuValid) const {
        if (imuValid) {
            const Mat3d rotation = state.orientation.normalized().toRotationMatrix();
            return rotation * (model_.mass * filteredSpecificForceBody_) - command.force;
        }
        return model_.mass * (filteredAcceleration_ - model_.gravity) - command.force;
    }
    void clearMotionFilters_() {
        filteredAcceleration_.setZero();
        filteredAngularAcceleration_.setZero();
        filteredSpecificForceBody_.setZero();
        filteredAngularVelocity_.setZero();
        previousImuGyro_.setZero();
        lastImuValid_ = false;
    }
    void updateImuFilters_(const WrenchImuSample& imu, double dt, bool sourceChanged) {
        if (sourceChanged) {
            filteredSpecificForceBody_ = imu.specificForceBody;
            filteredAngularVelocity_ = imu.angularVelocityBody;
            filteredAngularAcceleration_.setZero();
            previousImuGyro_ = imu.angularVelocityBody;
            return;
        }
        lowPass_(filteredSpecificForceBody_, imu.specificForceBody, dt, config_.velocityFilterTau);
        lowPass_(filteredAngularVelocity_, imu.angularVelocityBody, dt, config_.velocityFilterTau);
        const Vec3d angularAcceleration = (imu.angularVelocityBody - previousImuGyro_) / dt;
        previousImuGyro_ = imu.angularVelocityBody;
        lowPass_(filteredAngularAcceleration_, angularAcceleration, dt, config_.velocityFilterTau);
    }
    void updateStateFilters_(const UamState& state, double dt, bool sourceChanged) {
        const Vec3d acceleration = (state.velocity - previousVelocity_) / dt;
        const Vec3d angularAcceleration = (state.angularVelocity - previousAngularVelocity_) / dt;
        if (sourceChanged) {
            filteredAngularVelocity_ = state.angularVelocity;
            filteredAcceleration_ = acceleration;
            filteredAngularAcceleration_ = angularAcceleration;
            return;
        }
        lowPass_(filteredAngularVelocity_, state.angularVelocity, dt, config_.velocityFilterTau);
        lowPass_(filteredAcceleration_, acceleration, dt, config_.velocityFilterTau);
        lowPass_(filteredAngularAcceleration_, angularAcceleration, dt, config_.velocityFilterTau);
    }
    void updateForceFilters_(const Vec3d& forceRaw, const Vec3d& torqueRaw, double dt) {
        lowPass_(filteredForce_, forceRaw, dt, config_.forceFilterTau);
        lowPass_(filteredTorque_, torqueRaw, dt, config_.torqueFilterTau);
    }
    bool calibrationStable_(const UamState& state) const {
        return state.velocity.norm() < config_.calibMaxLinearSpeed && state.angularVelocity.norm() < config_.calibMaxAngularSpeed;
    }
    void startCalibration_(const Vec3d& forceRaw, const Vec3d& torqueRaw) {
        state_ = State::CALIBRATING;
        resetCalibration_();
        filteredForce_ = forceRaw;
        filteredTorque_ = torqueRaw;
    }
    void abortCalibration_() {
        state_ = State::STOPPED;
        resetCalibration_();
    }
    void updateCalibration_(const Vec3d& forceRaw, const Vec3d& torqueRaw, double dt) {
        updateForceFilters_(forceRaw, torqueRaw, dt);
        ++ calibSamples_;
        calibTime_ += dt;
        forceSum_ += filteredForce_;
        torqueSum_ += filteredTorque_;
        if (calibTime_ < config_.calibDuration) {
            return;
        }
        forceOffset_ = forceSum_ / static_cast<double>(calibSamples_);
        torqueOffset_ = torqueSum_ / static_cast<double>(calibSamples_);
        state_ = State::RUNNING;
        resetOutput_();
    }
    WrenchEstimate runningEstimate_(const Vec3d& forceRaw, const Vec3d& torqueRaw, double dt) {
        updateForceFilters_(forceRaw, torqueRaw, dt);
        Vec3d force = filteredForce_ - forceOffset_;
        Vec3d torque = filteredTorque_ - torqueOffset_;
        force = clamp_(applyGate_(force, config_.forceThreshold, config_.forceSteepness), config_.forceLimit);
        torque = clamp_(applyGate_(torque, config_.torqueThreshold, config_.torqueSteepness), config_.torqueLimit);
        if (lastOutput_.valid) {
            force = rateLimit_(force, lastOutput_.forceWorld, dt, config_.forceRateLimit);
            torque = rateLimit_(torque, lastOutput_.torqueBody, dt, config_.torqueRateLimit);
        }
        WrenchEstimate estimate;
        estimate.forceWorld = force;
        estimate.torqueBody = torque;
        estimate.valid = true;
        lastOutput_ = estimate;
        return estimate;
    }
    WrenchEstimate updateState_(const UamState& state, const Vec3d& forceRaw, const Vec3d& torqueRaw, double dt, bool allowCalibration) {
        const bool stable = calibrationStable_(state);
        switch (state_) {
            case State::STOPPED: {
                if (allowCalibration && stable) {
                    startCalibration_(forceRaw, torqueRaw);
                }
                return WrenchEstimate();
            }
            case State::CALIBRATING: {
                if (!allowCalibration || !stable) {
                    abortCalibration_();
                } else {
                    updateCalibration_(forceRaw, torqueRaw, dt);
                }
                return WrenchEstimate();
            }
            case State::RUNNING: {
                return runningEstimate_(forceRaw, torqueRaw, dt);
            }
        }
        return WrenchEstimate();
    }
    void resetCalibration_() {
        forceOffset_.setZero();
        torqueOffset_.setZero();
        forceSum_.setZero();
        torqueSum_.setZero();
        calibSamples_ = 0;
        calibTime_ = 0.0;
    }
    void resetOutput_() {
        lastOutput_ = WrenchEstimate();
    }
    static void lowPass_(Vec3d& value, const Vec3d& raw, double dt, double tau) {
        if (!(tau > 0.0)) {
            value = raw;
            return;
        }
        value += (dt / (tau + dt)) * (raw - value);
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
        return value.cwiseMax(Vec3d::Constant(-limit)).cwiseMin(Vec3d::Constant(limit));
    }
    static Vec3d rateLimit_(const Vec3d& value, const Vec3d& previous, double dt, double maxRate) {
        const double maxStep = maxRate * dt;
        Vec3d result = previous;
        for (int i = 0; i < 3; ++ i) {
            const double delta = std::clamp(value[i] - previous[i], -maxStep, maxStep);
            result[i] = previous[i] + delta;
        }
        return result;
    }

private:
    WrenchConfig config_;
    WrenchModel model_;
    State state_{State::STOPPED};
    bool hasPrevious_{false};
    Vec3d previousVelocity_{Vec3d::Zero()};
    Vec3d previousAngularVelocity_{Vec3d::Zero()};
    Vec3d filteredAcceleration_{Vec3d::Zero()};
    Vec3d filteredAngularAcceleration_{Vec3d::Zero()};
    Vec3d filteredSpecificForceBody_{Vec3d::Zero()};
    Vec3d filteredAngularVelocity_{Vec3d::Zero()};
    Vec3d previousImuGyro_{Vec3d::Zero()};
    bool lastImuValid_{false};
    WrenchEstimate raw_;
    Vec3d filteredForce_{Vec3d::Zero()};
    Vec3d filteredTorque_{Vec3d::Zero()};
    Vec3d forceOffset_{Vec3d::Zero()};
    Vec3d torqueOffset_{Vec3d::Zero()};
    Vec3d forceSum_{Vec3d::Zero()};
    Vec3d torqueSum_{Vec3d::Zero()};
    int calibSamples_{0};
    double calibTime_{0.0};
    WrenchEstimate lastOutput_;
};

} // arc
