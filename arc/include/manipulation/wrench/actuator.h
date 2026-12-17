#pragma once

#include <base/iarc.h>

#include <mutex>

namespace arc {

struct ActuatorWrenchSample {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d torqueBody{Vec3d::Zero()};
    double stamp{-1.0};
    bool valid{false};
};

class ActuatorWrenchSource {
public:
    virtual ~ActuatorWrenchSource() = default;
    virtual ActuatorWrenchSample sample() const = 0;
    virtual void reset() = 0;
};

class BufferedActuatorWrenchSource : public ActuatorWrenchSource {
public:
    void update(const ActuatorWrenchSample& sample) {
        std::lock_guard<std::mutex> lock(mutex_);
        sample_ = sample;
    }
    ActuatorWrenchSample sample() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return sample_;
    }
    void reset() override {
        std::lock_guard<std::mutex> lock(mutex_);
        sample_ = ActuatorWrenchSample();
    }
    bool fresh(double now, double timeout) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sample_.valid && now - sample_.stamp <= timeout;
    }
private:
    mutable std::mutex mutex_;
    ActuatorWrenchSample sample_;
};

} // arc