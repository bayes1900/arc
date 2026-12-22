#pragma once

#include <base/yaml.h>

namespace arc {

struct IirFilterConfig {
    Vec3d num{1.0, 0.0, 0.0};
    Vec3d den{1.0, 0.0, 0.0};
    double gain{1.0};

    void readYaml(const YamlReader& section) {
        section.readVec3("num", num);
        section.readVec3("den", den);
        section.read("gain", gain);
        section.rejectUnknown();
    }
    void validate(const std::string& prefix) const {
        misc::requireVec3(num, prefix + ".num");
        misc::requireVec3(den, prefix + ".den");
        misc::requireFinite(gain, prefix + ".gain");
        misc::require(std::abs(den[0]) > 1e-12, prefix + ".den[0] must be non-zero");
    }
};

class BiquadIIR {
public:
    void configure(const IirFilterConfig& config) {
        const double invA0 = 1.0 / config.den[0];
        b0_ = config.num[0] * config.gain * invA0;
        b1_ = config.num[1] * config.gain * invA0;
        b2_ = config.num[2] * config.gain * invA0;
        a1_ = config.den[1] * invA0;
        a2_ = config.den[2] * invA0;
    }
    void reset() {
        x1_ = 0.0;
        x2_ = 0.0;
        y1_ = 0.0;
        y2_ = 0.0;
        primed_ = false;
    }
    double filter(double x) {
        if (!primed_) {
            x1_ = x;
            x2_ = x;
            y1_ = x;
            y2_ = x;
            primed_ = true;
        }
        const double y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = x1_;
        x1_ = x;
        y2_ = y1_;
        y1_ = y;
        return y;
    }

private:
    double b0_{1.0};
    double b1_{0.0};
    double b2_{0.0};
    double a1_{0.0};
    double a2_{0.0};
    double x1_{0.0};
    double x2_{0.0};
    double y1_{0.0};
    double y2_{0.0};
    bool primed_{false};
};

class Vec3Biquad {
public:
    void configure(const IirFilterConfig& config) {
        for (auto& filter : filters_) {
            filter.configure(config);
        }
    }
    void reset() {
        for (auto& filter : filters_) {
            filter.reset();
        }
    }
    Vec3d filter(const Vec3d& input) {
        return Vec3d(filters_[0].filter(input[0]), filters_[1].filter(input[1]), filters_[2].filter(input[2]));
    }

private:
    std::array<BiquadIIR, 3> filters_;
};

class Vec4Biquad {
public:
    void configure(const IirFilterConfig& config) {
        for (auto& filter : filters_) {
            filter.configure(config);
        }
    }
    void reset() {
        for (auto& filter : filters_) {
            filter.reset();
        }
    }
    std::array<double, 4> filter(const std::array<double, 4>& input) {
        return {{
            filters_[0].filter(input[0]),
            filters_[1].filter(input[1]),
            filters_[2].filter(input[2]),
            filters_[3].filter(input[3]),
        }};
    }

private:
    std::array<BiquadIIR, 4> filters_;
};

} // arc
