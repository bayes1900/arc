#pragma once

#include <base/filter.h>
#include <base/iarc.h>
#include <manipulation/config/wrench.h>
#include <manipulation/core/data.h>
#include <manipulation/wrench/imu.h>

namespace arc {

struct WrenchModel {
    double mass{0.0};
    Vec3d gravity{Vec3d::Zero()};
    Mat3d inertia{Mat3d::Identity()};
};

struct WrenchActuatorSample {
    double stamp{0.0};
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d torqueBody{Vec3d::Zero()};
    bool valid{false};
};

class WrenchEstimator {
public:
    WrenchEstimator(const WrenchConfig& config, const WrenchModel& model)
        : config_(config)
        , model_(model)
    {
        sensorFilter_.configure(config_.sensorGeneral);
        angularVelocityFilter_.configure(config_.sensorGeneral);
        omegaDotFilter_.configure(config_.omegaDot);
        externalForceFilter_.configure(config_.wrenchFilter);
        externalTorqueFilter_.configure(config_.wrenchFilter);
        commandForceFilter_.configure(config_.sensorGeneral);
        commandTorqueFilter_.configure(config_.sensorGeneral);
    }

public:
    void setModel(const WrenchModel& model) {
        const bool calibrationAffected = model.mass != model_.mass || !model.gravity.isApprox(model_.gravity, 1e-12);
        model_ = model;
        if (calibrationAffected) {
            invalidateCalibration_();
        }
    }
    const Vec3d& rawDistForceWorld() const {
        return rawDist_.forceWorld;
    }
    const Vec3d& rawDistTorqueBody() const {
        return rawDist_.torqueBody;
    }
    const Vec3d& measurementForceWorld() const {
        return measurement_.forceWorld;
    }
    const Vec3d& measurementTorqueBody() const {
        return measurement_.torqueBody;
    }
    bool measurementValid() const {
        return measurement_.valid;
    }
    void reset() {
        state_ = State::STOPPED;
        hasPrevious_ = false;
        previousVelocity_.setZero();
        previousAngularVelocity_.setZero();
        hasPreviousImuGyro_ = false;
        previousImuGyro_.setZero();
        lastImuValid_ = false;
        sensorFilter_.reset();
        angularVelocityFilter_.reset();
        omegaDotFilter_.reset();
        externalForceFilter_.reset();
        externalTorqueFilter_.reset();
        commandForceFilter_.reset();
        commandTorqueFilter_.reset();
        hasAppliedCommand_ = false;
        filteredCommandForceWorld_.setZero();
        filteredCommandTorqueBody_.setZero();
        actuatorForceWorld_.setZero();
        actuatorTorqueBody_.setZero();
        clearCalibration_();
        resetGate_();
        measurement_ = WrenchEstimate();
        rawDist_ = WrenchEstimate();
    }

public:
    WrenchEstimate update(
        const UamState& state,
        const WrenchCommand& command,
        double dt,
        bool allowCalibration,
        const Vec3d& armTorqueBody=Vec3d::Zero(),
        const WrenchImuSample& imu=WrenchImuSample(),
        const WrenchActuatorSample& actuator=WrenchActuatorSample()
    ) {
        if (!config_.enabled) {
            reset();
            return WrenchEstimate();
        }
        const bool imuValid = imuSampleValid_(state, imu);
        const bool sourceChanged = imuValid != lastImuValid_;
        lastImuValid_ = imuValid;
        updateActuatorWrench_(command, dt, actuator);
        if (sourceChanged) {
            resetSourceFilters_();
        }
        if (imuValid) {
            updateImuMeasurement_(state, dt, imu, armTorqueBody);
        } else if (hasPrevious_) {
            updateOdomMeasurement_(state, dt, armTorqueBody);
        } else {
            rememberState_(state);
            return WrenchEstimate();
        }
        measurement_.valid = true;
        rawDist_.forceWorld = externalForceFilter_.filter(measurement_.forceWorld);
        rawDist_.torqueBody = externalTorqueFilter_.filter(measurement_.torqueBody);
        rawDist_.valid = true;
        const WrenchEstimate estimate = updateState_(state, rawDist_, dt, allowCalibration);
        rememberState_(state);
        return estimate;
    }
    bool running() const {
        return state_ == State::RUNNING;
    }
    bool calibrating() const {
        return state_ == State::CALIBRATING;
    }
    bool suspended() const {
        return state_ == State::SUSPENDED;
    }
    bool calibrationValid() const {
        return calibrationValid_;
    }
    bool calibrationStale() const {
        return calibrationStale_;
    }

private:
    enum class State : uint8_t {
        STOPPED = 0,
        CALIBRATING = 1,
        RUNNING = 2,
        SUSPENDED = 3,
    };
    Vec3d inertialTorque_(const Vec3d& angularVelocity, const Vec3d& angularAcceleration) const {
        return model_.inertia * angularAcceleration + angularVelocity.cross(model_.inertia * angularVelocity);
    }
    static bool imuSampleValid_(const UamState& state, const WrenchImuSample& imu) {
        return imu.valid
            && state.orientation.coeffs().allFinite()
            && state.orientation.squaredNorm() > 1e-9
            && imu.specificForceBody.allFinite()
            && imu.angularVelocityBody.allFinite();
    }
    void resetSourceFilters_() {
        sensorFilter_.reset();
        angularVelocityFilter_.reset();
        omegaDotFilter_.reset();
        hasPreviousImuGyro_ = false;
    }
    void updateImuMeasurement_(const UamState& state, double dt, const WrenchImuSample& imu, const Vec3d& armTorqueBody) {
        Vec3d angularAcceleration = Vec3d::Zero();
        if (imu.angularAccelerationValid) {
            angularAcceleration = imu.angularAccelerationBody;
        } else if (hasPreviousImuGyro_) {
            angularAcceleration = (imu.angularVelocityBody - previousImuGyro_) / dt;
        }
        previousImuGyro_ = imu.angularVelocityBody;
        hasPreviousImuGyro_ = true;
        const Vec3d filteredSpecificForce = sensorFilter_.filter(imu.specificForceBody);
        const Vec3d filteredAngularVelocity = angularVelocityFilter_.filter(imu.angularVelocityBody);
        const Vec3d filteredAngularAcceleration = omegaDotFilter_.filter(angularAcceleration);
        const Mat3d rotation = state.orientation.normalized().toRotationMatrix();
        measurement_.forceWorld = rotation * (model_.mass * filteredSpecificForce) - actuatorForceWorld_;
        measurement_.torqueBody = inertialTorque_(filteredAngularVelocity, filteredAngularAcceleration) - actuatorTorqueBody_ - armTorqueBody;
    }
    void updateOdomMeasurement_(const UamState& state, double dt, const Vec3d& armTorqueBody) {
        const Vec3d acceleration = (state.velocity - previousVelocity_) / dt;
        const Vec3d angularAcceleration = (state.angularVelocity - previousAngularVelocity_) / dt;
        const Vec3d filteredAngularVelocity = angularVelocityFilter_.filter(state.angularVelocity);
        const Vec3d filteredAcceleration = sensorFilter_.filter(acceleration);
        const Vec3d filteredAngularAcceleration = omegaDotFilter_.filter(angularAcceleration);
        measurement_.forceWorld = model_.mass * (filteredAcceleration - model_.gravity) - actuatorForceWorld_;
        measurement_.torqueBody = inertialTorque_(filteredAngularVelocity, filteredAngularAcceleration) - actuatorTorqueBody_ - armTorqueBody;
    }
    void rememberState_(const UamState& state) {
        previousVelocity_ = state.velocity;
        previousAngularVelocity_ = state.angularVelocity;
        hasPrevious_ = true;
    }
    void updateActuatorWrench_(const WrenchCommand& command, double dt, const WrenchActuatorSample& actuator) {
        const bool measuredValid = actuator.valid && actuator.forceWorld.allFinite() && actuator.torqueBody.allFinite();
        const bool measured = config_.actuator.thrustType == 1 && measuredValid;
        if (measured) {
            hasAppliedCommand_ = false;
            actuatorForceWorld_ = actuator.forceWorld;
            actuatorTorqueBody_ = actuator.torqueBody;
            return;
        }
        const double tau = config_.actuator.timeConstant;
        const double alpha = !(tau > 0.0) ? 1.0 : dt / (dt + tau);
        if (!hasAppliedCommand_) {
            hasAppliedCommand_ = true;
            filteredCommandForceWorld_.setZero();
            filteredCommandTorqueBody_.setZero();
            commandForceFilter_.reset();
            commandTorqueFilter_.reset();
        }
        const Vec3d delayedForce = alpha * command.force + (1.0 - alpha) * filteredCommandForceWorld_;
        const Vec3d delayedTorque = alpha * command.torque + (1.0 - alpha) * filteredCommandTorqueBody_;
        filteredCommandForceWorld_ = commandForceFilter_.filter(delayedForce);
        filteredCommandTorqueBody_ = commandTorqueFilter_.filter(delayedTorque);
        actuatorForceWorld_ = filteredCommandForceWorld_;
        actuatorTorqueBody_ = filteredCommandTorqueBody_;
    }
    bool calibrationVelocityBelow_(const UamState& state) const {
        return misc::belowThreshold(state.velocity, config_.linVelThreshCalib) && misc::belowThreshold(state.angularVelocity, config_.angVelThreshCalib);
    }
    bool runningVelocityBelow_(const UamState& state) const {
        return misc::belowThreshold(state.velocity, config_.linVelThreshStop) && misc::belowThreshold(state.angularVelocity, config_.angVelThreshStop);
    }
    bool wrenchBelowCalibration_(const WrenchEstimate& wrench) const {
        return misc::belowThreshold(wrench.forceWorld, config_.extForceThreshCalib) && misc::belowThreshold(wrench.torqueBody, config_.extTorqueThreshCalib);
    }
    void startCalibration_() {
        state_ = State::CALIBRATING;
        resetCalibrationSamples_();
        resetGate_();
    }
    void abortCalibration_(bool velocityWithinStop) {
        resetCalibrationSamples_();
        resetGate_();
        if (!calibrationValid_) {
            state_ = State::STOPPED;
        } else {
            state_ = velocityWithinStop ? State::RUNNING : State::SUSPENDED;
        }
    }
    void invalidateCalibration_() {
        if (state_ == State::CALIBRATING) {
            resetCalibrationSamples_();
            resetGate_();
            state_ = calibrationValid_ ? State::SUSPENDED : State::STOPPED;
        }
        if (calibrationValid_) {
            calibrationStale_ = true;
        }
    }
    void updateCalibration_(const WrenchEstimate& rawDist, double dt) {
        ++ calibSamples_;
        calibTime_ += dt;
        forceSum_ += rawDist.forceWorld;
        torqueSum_ += rawDist.torqueBody;
        if (calibTime_ < config_.calibDuration) {
            return;
        }
        forceOffset_ = forceSum_ / static_cast<double>(calibSamples_);
        torqueOffset_ = torqueSum_ / static_cast<double>(calibSamples_);
        calibrationValid_ = true;
        calibrationStale_ = false;
        state_ = State::RUNNING;
    }
    WrenchEstimate runningEstimate_(const WrenchEstimate& rawDist) {
        const Vec3d calibratedForce = rawDist.forceWorld - forceOffset_;
        const Vec3d calibratedTorque = rawDist.torqueBody - torqueOffset_;
        WrenchEstimate estimate;
        for (int i = 0; i < 3; ++ i) {
            forceGate_[i] = misc::sigmoid(std::abs(calibratedForce[i]), config_.forceThreshold, config_.forceSteepness);
            torqueGate_[i] = misc::sigmoid(std::abs(calibratedTorque[i]), config_.torqueThreshold, config_.torqueSteepness);
            estimate.forceWorld[i] = std::clamp(calibratedForce[i] * forceGate_[i], -config_.extForceLimit[i], config_.extForceLimit[i]);
            estimate.torqueBody[i] = std::clamp(calibratedTorque[i] * torqueGate_[i], -config_.extTorqueLimit[i], config_.extTorqueLimit[i]);
        }
        estimate.valid = true;
        return estimate;
    }
    WrenchEstimate updateState_(const UamState& state, const WrenchEstimate& rawDist, double dt, bool allowCalibration) {
        switch (state_) {
            case State::STOPPED: {
                if (allowCalibration && calibrationVelocityBelow_(state) && wrenchBelowCalibration_(rawDist)) {
                    startCalibration_();
                }
                return WrenchEstimate();
            }
            case State::CALIBRATING: {
                if (!allowCalibration || !runningVelocityBelow_(state) || !wrenchBelowCalibration_(rawDist)) {
                    abortCalibration_(runningVelocityBelow_(state));
                } else {
                    updateCalibration_(rawDist, dt);
                }
                return WrenchEstimate();
            }
            case State::RUNNING: {
                if (!runningVelocityBelow_(state)) {
                    state_ = State::SUSPENDED;
                    resetGate_();
                    return WrenchEstimate();
                }
                if (calibrationStale_ && allowCalibration && calibrationVelocityBelow_(state) && wrenchBelowCalibration_(rawDist)) {
                    startCalibration_();
                    return WrenchEstimate();
                }
                return runningEstimate_(rawDist);
            }
            case State::SUSPENDED: {
                if (calibrationStale_ && allowCalibration && calibrationVelocityBelow_(state) && wrenchBelowCalibration_(rawDist)) {
                    startCalibration_();
                    return WrenchEstimate();
                }
                if (runningVelocityBelow_(state)) {
                    state_ = State::RUNNING;
                    return runningEstimate_(rawDist);
                }
                return WrenchEstimate();
            }
        }
        return WrenchEstimate();
    }
    void resetCalibrationSamples_() {
        forceSum_.setZero();
        torqueSum_.setZero();
        calibSamples_ = 0;
        calibTime_ = 0.0;
    }
    void clearCalibration_() {
        forceOffset_.setZero();
        torqueOffset_.setZero();
        calibrationValid_ = false;
        calibrationStale_ = false;
        resetCalibrationSamples_();
    }
    void resetGate_() {
        forceGate_.fill(0.0);
        torqueGate_.fill(0.0);
    }

private:
    WrenchConfig config_;
    WrenchModel model_;
    State state_{State::STOPPED};
    bool hasPrevious_{false};
    Vec3d previousVelocity_{Vec3d::Zero()};
    Vec3d previousAngularVelocity_{Vec3d::Zero()};
    Vec3d previousImuGyro_{Vec3d::Zero()};
    bool hasPreviousImuGyro_{false};
    bool lastImuValid_{false};
    Vec3Biquad sensorFilter_;
    Vec3Biquad angularVelocityFilter_;
    Vec3Biquad omegaDotFilter_;
    Vec3Biquad externalForceFilter_;
    Vec3Biquad externalTorqueFilter_;
    Vec3Biquad commandForceFilter_;
    Vec3Biquad commandTorqueFilter_;
    bool hasAppliedCommand_{false};
    Vec3d filteredCommandForceWorld_{Vec3d::Zero()};
    Vec3d filteredCommandTorqueBody_{Vec3d::Zero()};
    Vec3d actuatorForceWorld_{Vec3d::Zero()};
    Vec3d actuatorTorqueBody_{Vec3d::Zero()};
    WrenchEstimate measurement_;
    WrenchEstimate rawDist_;
    bool calibrationValid_{false};
    bool calibrationStale_{false};
    Vec3d forceOffset_{Vec3d::Zero()};
    Vec3d torqueOffset_{Vec3d::Zero()};
    Vec3d forceSum_{Vec3d::Zero()};
    Vec3d torqueSum_{Vec3d::Zero()};
    int calibSamples_{0};
    double calibTime_{0.0};
    std::array<double, 3> forceGate_{{0.0, 0.0, 0.0}};
    std::array<double, 3> torqueGate_{{0.0, 0.0, 0.0}};
};

} // arc
