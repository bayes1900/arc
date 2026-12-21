#pragma once

#include <base/iarc.h>

namespace arc {

struct ActuatorWrenchSample {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d torqueBody{Vec3d::Zero()};
    double stamp{-1.0};
    bool valid{false};
};

class BufferedActuatorWrenchSource {
public:
    void update(const ActuatorWrenchSample& sample) {
        std::lock_guard<std::mutex> lock(mutex_);
        sample_ = sample;
    }
    ActuatorWrenchSample sample() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sample_;
    }
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        sample_ = ActuatorWrenchSample();
    }
    bool fresh(double now, double timeout) const {
        ActuatorWrenchSample sample;
        return freshSample(now, timeout, sample);
    }
    bool freshSample(double now, double timeout, ActuatorWrenchSample& sample) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const double age = now - sample_.stamp;
        if (!sample_.valid || !std::isfinite(age) || age < 0.0 || age > timeout) {
            return false;
        }
        sample = sample_;
        return true;
    }

private:
    mutable std::mutex mutex_;
    ActuatorWrenchSample sample_;
};

} // arc
