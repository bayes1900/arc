#pragma once

#include <base/iarc.h>
#include <manipulation/config/tracker.h>
#include <manipulation/core/data.h>

namespace arc {

class TrackerCore {
public:
    void reset() {
        filtered_ = TaskTarget();
        ageOffset_ = 0.0;
    }

protected:
    TrackerCore(double maxTargetAge)
        : maxTargetAge_(maxTargetAge)
    {}
    bool trackingFresh_(double now) const {
        if (!std::isfinite(now) || !filtered_.valid || !filtered_.isFinite()
            || now < filtered_.stamp) {
            return false;
        }
        return !(maxTargetAge_ > 0.0 && std::max(filtered_.age, ageAt_(now)) > maxTargetAge_);
    }
    double ageAt_(double now) const {
        return std::isfinite(now)
            ? std::max(0.0, now - filtered_.stamp) + ageOffset_
            : ageOffset_;
    }

protected:
    double maxTargetAge_;
    TaskTarget filtered_;
    double ageOffset_{0.0};
};

class TargetTracker : public TrackerCore {
public:
    TargetTracker(const TrackerConfig& params, double maxTargetAge)
        : TrackerCore(maxTargetAge)
        , params_(params)
    {}
    bool update(const TaskTarget& measurement, double now) {
        if (!std::isfinite(now) || !measurement.isFinite()
            || measurement.age < 0.0 || measurement.stamp > now + 1e-6) {
            return markLost_();
        }
        const double receiptAge = now - measurement.stamp;
        const double measurementAge = std::max(measurement.age, receiptAge);
        if (!measurement.valid || measurementAge > params_.maxMeasurementAge
            || (maxTargetAge_ > 0.0 && measurementAge > maxTargetAge_)) {
            return markLost_();
        }
        const double ageOffset = std::max(0.0, measurementAge - receiptAge);
        if (!filtered_.valid) {
            return startTracking_(measurement, measurementAge, ageOffset, false);
        }
        const double dt = measurement.stamp - filtered_.stamp;
        if (dt <= 1e-4) {
            return false;
        }
        if (dt > params_.maxUpdateGap) {
            return startTracking_(measurement, measurementAge, ageOffset, true);
        }
        if (isOutlier_(measurement, dt)) {
            return markLost_();
        }
        const TaskTarget predicted = predictedAt_(measurement.stamp);
        const Vec3d positionOld = predicted.pose.translation();
        const Vec3d positionMeasurement = measurement.pose.translation();
        const Vec3d positionNew = positionOld + params_.positionGain * (positionMeasurement - positionOld);
        const Vec3d velocityRaw = (positionNew - filtered_.pose.translation()) / dt;
        Vec3d velocityNew = filtered_.linearVelocity + params_.velocityGain * (velocityRaw - filtered_.linearVelocity);
        if (params_.measurementVelocityGain > 0.0 && measurement.linearVelocity.norm() <= params_.maxLinearVelocity) {
            velocityNew += params_.measurementVelocityGain * (measurement.linearVelocity - velocityNew);
        }
        velocityNew = clampVelocity_(velocityNew, params_.maxLinearVelocity);
        const Eigen::Quaterniond orientationOld(predicted.pose.linear());
        const Eigen::Quaterniond orientationMeasurement(measurement.pose.linear());
        Eigen::Quaterniond orientationNew = orientationOld.slerp(params_.orientationGain, orientationMeasurement);
        orientationNew.normalize();
        const Vec3d angularVelocityRaw = misc::rotationError(orientationNew.toRotationMatrix(), filtered_.pose.linear()) / dt;
        Vec3d angularVelocityNew = filtered_.angularVelocity + params_.angularVelocityGain * (angularVelocityRaw - filtered_.angularVelocity);
        if (params_.measurementVelocityGain > 0.0 && measurement.angularVelocity.norm() <= params_.maxAngularVelocity) {
            angularVelocityNew += params_.measurementVelocityGain * (measurement.angularVelocity - angularVelocityNew);
        }
        angularVelocityNew = clampVelocity_(angularVelocityNew, params_.maxAngularVelocity);
        filtered_.stamp = measurement.stamp;
        filtered_.pose.translation() = positionNew;
        filtered_.pose.linear() = orientationNew.toRotationMatrix();
        filtered_.linearVelocity = velocityNew;
        filtered_.angularVelocity = angularVelocityNew;
        filtered_.age = measurementAge;
        filtered_.valid = true;
        ageOffset_ = ageOffset;
        lostFrames_ = 0;
        return true;
    }
    bool predicted(double now, TaskTarget& target) const {
        if (!trackingFresh_(now)) {
            return false;
        }
        target = predictedAt_(now);
        target.age = std::max(filtered_.age, ageAt_(now));
        return true;
    }
    const TaskTarget& target() const {
        return filtered_;
    }
    bool tracking() const {
        return filtered_.valid;
    }
    void reset() {
        TrackerCore::reset();
        lostFrames_ = 0;
    }

private:
    static Vec3d clampVelocity_(const Vec3d& velocity, double limit) {
        if (!velocity.allFinite()) {
            return Vec3d::Zero();
        }
        if (velocity.norm() > limit) {
            return limit * velocity.normalized();
        }
        return velocity;
    }
    bool markLost_() {
        ++ lostFrames_;
        if (lostFrames_ >= params_.maxLostFrames) {
            reset();
        }
        return false;
    }
    bool startTracking_(const TaskTarget& measurement, double measurementAge,
        double ageOffset, bool resetVelocity) {
        filtered_ = measurement;
        filtered_.age = measurementAge;
        filtered_.valid = true;
        ageOffset_ = ageOffset;
        if (resetVelocity) {
            filtered_.linearVelocity.setZero();
            filtered_.angularVelocity.setZero();
        } else {
            filtered_.linearVelocity = clampVelocity_(filtered_.linearVelocity, params_.maxLinearVelocity);
            filtered_.angularVelocity = clampVelocity_(filtered_.angularVelocity, params_.maxAngularVelocity);
        }
        lostFrames_ = 0;
        return true;
    }
    TaskTarget predictedAt_(double stamp) const {
        TaskTarget result = filtered_;
        const double dt = std::clamp(stamp - filtered_.stamp, 0.0, params_.maxPredictionHorizon);
        result.pose.translation() += filtered_.linearVelocity * dt;
        const Vec3d rotation = filtered_.angularVelocity * dt;
        if (rotation.norm() > 1e-12) {
            const Eigen::Quaterniond delta(Eigen::AngleAxisd(rotation.norm(), rotation.normalized()));
            result.pose.linear() = (delta * Eigen::Quaterniond(filtered_.pose.linear())).normalized().toRotationMatrix();
        }
        result.stamp = stamp;
        return result;
    }
    bool isOutlier_(const TaskTarget& measurement, double dt) const {
        const double effectiveDt = std::clamp(dt, 0.0, params_.maxPredictionHorizon);
        const TaskTarget predicted = predictedAt_(measurement.stamp);
        const double positionJump = (measurement.pose.translation() - predicted.pose.translation()).norm();
        const double allowedPosition = params_.maxPositionJump
            + 2.0 * filtered_.linearVelocity.norm() * effectiveDt;
        if (positionJump > allowedPosition) {
            return true;
        }
        const Vec3d orientationJump = misc::rotationError(
            measurement.pose.linear(), predicted.pose.linear());
        const double allowedOrientation = params_.maxOrientationJump
            + 2.0 * filtered_.angularVelocity.norm() * effectiveDt;
        return orientationJump.norm() > allowedOrientation;
    }

private:
    TrackerConfig params_;
    int lostFrames_{0};
};

class BaseTargetTracker : public TrackerCore {
public:
    BaseTargetTracker(double maxTargetAge)
        : TrackerCore(maxTargetAge)
    {}
    bool update(const TaskTarget& target) {
        if (!target.valid || !target.isFinite() || target.age < 0.0) {
            reset();
            return false;
        }
        if (filtered_.valid && target.stamp <= filtered_.stamp) {
            return false;
        }
        filtered_ = target;
        ageOffset_ = 0.0;
        return true;
    }
    bool predicted(double now, TaskTarget& target) const {
        if (!trackingFresh_(now)) {
            return false;
        }
        target = filtered_;
        target.age = std::max(filtered_.age, ageAt_(now));
        return true;
    }
};

} // arc
