#pragma once

#include <base/base.h>
#include <lio/estimator.h>
#include <lio/lioconfig.h>
#include <lio/liotypes.h>
#include <lio/preprocessor.h>
#include <condition_variable>
#include <thread>

namespace arc {

class LioPipeline {
public:
    explicit LioPipeline(const LioConfig& config, bool publishCloud = true)
        : estimator_(config)
        , preprocessor_(config)
        , publishCloud_(publishCloud)
    {}
    ~LioPipeline() {
        stop();
    }
    LioPipeline(const LioPipeline&) = delete;
    LioPipeline& operator=(const LioPipeline&) = delete;

    void start() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            return;
        }
        running_ = true;
        worker_ = std::thread([this]() { run_(); });
    }
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_ = false;
        }
        condition_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }
    void addLidar(LidarFrame frame) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!lidarBuffer_.empty() && frame.stamp < lastLidarStamp_) {
                std::cerr << "[lio] lidar loop back, clear buffer" << std::endl;
                lidarBuffer_.clear();
            }
            const double stamp = frame.stamp;
            lidarBuffer_.push_back(std::move(frame));
            lastLidarStamp_ = stamp;
            while (lidarBuffer_.size() > MAX_LIDAR_BUFFER) {
                lidarBuffer_.pop_front();
            }
        }
        condition_.notify_all();
    }
    void addImu(const ImuSample& imu) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!imuBuffer_.empty() && imu.time < lastImuStamp_) {
                std::cerr << "[lio] imu loop back, clear buffer" << std::endl;
                imuBuffer_.clear();
            }
            imuBuffer_.push_back(imu);
            lastImuStamp_ = imu.time;
            while (imuBuffer_.size() > MAX_IMU_BUFFER) {
                imuBuffer_.pop_front();
            }
            imuHistory_.push_back(imu);
            while (imuHistory_.size() > MAX_FAST_IMU_HISTORY) {
                imuHistory_.pop_front();
            }
        }
        {
            std::lock_guard<std::mutex> lock(fastMutex_);
            propagateFast_(imu);
        }
        condition_.notify_all();
    }
    bool getOutput(LioOutput& output) {
        std::lock_guard<std::mutex> lock(outputMutex_);
        if (!hasOutput_) {
            return false;
        }
        output = output_;
        return true;
    }
    bool getFastOutput(LioOutput& output) {
        std::lock_guard<std::mutex> lock(fastMutex_);
        if (!fastValid_) {
            return false;
        }
        output.valid = true;
        output.stamp = fastStamp_;
        output.position = fastState_.pos;
        output.rotation = fastState_.rot.toRotationMatrix();
        output.velocity = fastState_.vel;
        output.angularVelocity = fastGyro_ - Vec3d(fastState_.bg);
        output.cloud.reset();
        return true;
    }
    double lastLidarStamp() {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastLidarStamp_;
    }
    double lastImuStamp() {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastImuStamp_;
    }
    int effectivePoints() {
        std::lock_guard<std::mutex> lock(outputMutex_);
        return scanEffectivePoints_;
    }
    double matchResidual() {
        std::lock_guard<std::mutex> lock(outputMutex_);
        return scanResidual_;
    }
    double positionJump() {
        std::lock_guard<std::mutex> lock(outputMutex_);
        return lastPositionJump_;
    }
    double scanVelocityJump() {
        std::lock_guard<std::mutex> lock(outputMutex_);
        return lastScanVelocityJump_;
    }
    void setDegradedThresholds(int points, double residual) {
        degradedPoints_ = points;
        degradedResidual_ = residual;
    }
    bool scanDegraded() {
        std::lock_guard<std::mutex> lock(outputMutex_);
        if (!hasOutput_) {
            return false;
        }
        return scanEffectivePoints_ < degradedPoints_
            || (scanEffectivePoints_ > 0 && scanResidual_ > degradedResidual_);
    }

private:
    void propagateFast_(const ImuSample& imu) {
        if (!fastValid_ || imu.time <= fastStamp_) {
            return;
        }
        const double dt = imu.time - fastStamp_;
        if (dt >= MAX_FAST_DT) {
            return;
        }
        LioInput input;
        input.acc = LioVect3(imu.accel * fastAccScale_);
        input.gyro = LioVect3(imu.gyro);
        fastState_.oPlus(lioGetF(fastState_, input), dt);
        fastStamp_ = imu.time;
        fastGyro_ = imu.gyro;
    }
    void resetFast_(double stamp) {
        fastState_ = estimator_.stateCopy();
        fastStamp_ = stamp;
        fastAccScale_ = estimator_.imuAccScale();
        fastValid_ = true;
        fastGyro_ = Vec3d::Zero();
        for (const ImuSample& imu : imuHistory_) {
            propagateFast_(imu);
        }
    }
    void run_() {
        while (true) {
            MeasurementGroup measurement;
            LidarFrame frame;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                condition_.wait(lock, [this]() {
                    return !running_ || (!lidarBuffer_.empty() && !imuBuffer_.empty());
                });
                if (!running_) {
                    return;
                }

                frame = std::move(lidarBuffer_.front());
                condition_.wait(lock, [this, endTime = frame.endTime]() {
                    return !running_ || (!imuBuffer_.empty() && imuBuffer_.back().time >= endTime);
                });
                if (!running_) {
                    return;
                }

                measurement.lidarBeginTime = frame.stamp;
                measurement.lidarEndTime = frame.endTime;
                measurement.lidar = std::make_shared<LioCloud>();

                while (!imuBuffer_.empty() && imuBuffer_.front().time <= frame.endTime) {
                    measurement.imu.push_back(imuBuffer_.front());
                    imuBuffer_.pop_front();
                }
                lidarBuffer_.pop_front();
            }
            try {
                preprocessor_.process(frame, *measurement.lidar);
            } catch (const std::exception& error) {
                std::cerr << "[lio] preprocess failed: " << error.what() << std::endl;
                continue;
            }

            bool processed = false;
            try {
                processed = estimator_.process(measurement);
            } catch (const std::exception& error) {
                std::cerr << "[lio] estimator failed: " << error.what() << std::endl;
                continue;
            }
            if (!processed) {
                continue;
            }
            const LioState scanState = estimator_.stateCopy();
            LioOutput output;
            output.valid = true;
            output.stamp = measurement.lidarEndTime;
            output.position = scanState.pos;
            output.rotation = scanState.rot.toRotationMatrix();
            output.velocity = scanState.vel;
            if (!measurement.imu.empty()) {
                output.angularVelocity = Vec3d(measurement.imu.back().gyro)
                    - Vec3d(scanState.bg);
            }
            if (publishCloud_) {
                output.cloud = estimator_.registeredCloud();
            }
            {
                std::lock_guard<std::mutex> lock(outputMutex_);
                lastPositionJump_ = hasOutput_
                    ? (scanState.pos - scanPosition_).norm() : 0.0;
                lastScanVelocityJump_ = hasOutput_
                    ? (scanState.vel - previousScanVelocity_).norm() : 0.0;
                previousScanVelocity_ = scanState.vel;
                scanPosition_ = scanState.pos;
                scanEffectivePoints_ = estimator_.effectivePoints();
                scanResidual_ = estimator_.meanResidual();
                output_ = std::move(output);
                hasOutput_ = true;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            std::lock_guard<std::mutex> fastLock(fastMutex_);
            resetFast_(measurement.lidarEndTime);
        }
    }

private:
    static constexpr size_t MAX_LIDAR_BUFFER = 20;
    static constexpr size_t MAX_IMU_BUFFER = 5000;
    static constexpr size_t MAX_FAST_IMU_HISTORY = 400;
    static constexpr double MAX_FAST_DT = 0.1;

    LioEstimator estimator_;
    PointPreprocessor preprocessor_;
    bool publishCloud_{true};

    std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<LidarFrame> lidarBuffer_;
    std::deque<ImuSample> imuBuffer_;
    std::deque<ImuSample> imuHistory_;
    double lastLidarStamp_{-1.0};
    double lastImuStamp_{-1.0};
    bool running_{false};
    std::thread worker_;

    std::mutex outputMutex_;
    LioOutput output_;
    bool hasOutput_{false};
    int scanEffectivePoints_{0};
    double scanResidual_{0.0};
    int degradedPoints_{0};
    double degradedResidual_{1e9};
    double lastPositionJump_{0.0};
    double lastScanVelocityJump_{0.0};
    Vec3d previousScanVelocity_{Vec3d::Zero()};
    Vec3d scanPosition_{Vec3d::Zero()};

    std::mutex fastMutex_;
    bool fastValid_{false};
    LioState fastState_;
    double fastStamp_{0.0};
    Vec3d fastGyro_{Vec3d::Zero()};
    double fastAccScale_{1.0};
};

} // arc