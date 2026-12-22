#pragma once

#include <base/iarc.h>

namespace arc {

struct WrenchImuSample {
    double stamp{0.0};
    Vec3d specificForceBody{Vec3d::Zero()};
    Vec3d angularVelocityBody{Vec3d::Zero()};
    Vec3d angularAccelerationBody{Vec3d::Zero()};
    bool angularAccelerationValid{false};
    bool valid{false};
};

class ImuWrenchPreprocessor {
public:
    void reset() {
        count_ = 0;
        hasLastStamp_ = false;
        lastStamp_ = 0.0;
    }
    bool update(const WrenchImuSample& raw, WrenchImuSample& processed) {
        if (!raw.valid || !std::isfinite(raw.stamp) || !raw.specificForceBody.allFinite() || !raw.angularVelocityBody.allFinite()) {
            reset();
            return false;
        }
        if (hasLastStamp_) {
            const double gap = raw.stamp - lastStamp_;
            if (gap <= 1e-9) {
                return false;
            }
            if (gap > MAX_GAP) {
                reset();
            }
        }
        if (count_ < 5) {
            gyroHistory_[count_] = raw.angularVelocityBody;
            stampHistory_[count_] = raw.stamp;
            ++ count_;
        } else {
            for (int i = 0; i < 4; ++ i) {
                gyroHistory_[i] = gyroHistory_[i + 1];
                stampHistory_[i] = stampHistory_[i + 1];
            }
            gyroHistory_[4] = raw.angularVelocityBody;
            stampHistory_[4] = raw.stamp;
        }
        hasLastStamp_ = true;
        lastStamp_ = raw.stamp;
        processed = raw;
        processed.angularAccelerationBody.setZero();
        processed.angularAccelerationValid = true;
        if (count_ == 5) {
            const double dt = (stampHistory_[4] - stampHistory_[0]) / 4.0;
            if (std::isfinite(dt) && dt > MIN_DT) {
                const Vec3d numerator = -gyroHistory_[4] + 8.0 * gyroHistory_[3] - 8.0 * gyroHistory_[1] + gyroHistory_[0];
                processed.angularAccelerationBody = numerator / (12.0 * dt);
            }
        }
        return true;
    }

private:
    static constexpr double MIN_DT = 1e-5;
    static constexpr double MAX_GAP = 0.2;
    std::array<Vec3d, 5> gyroHistory_{};
    std::array<double, 5> stampHistory_{};
    int count_{0};
    bool hasLastStamp_{false};
    double lastStamp_{0.0};
};

} // arc
