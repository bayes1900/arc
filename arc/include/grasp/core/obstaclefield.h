#pragma once

#include <base/iarc.h>

#include <algorithm>
#include <cmath>

namespace arc {

class ObstacleField {
public:
    virtual ~ObstacleField() = default;
    virtual bool ready() const = 0;
    virtual bool query(const Vec3d& position, Vec4d& linearization) const = 0;
};

class EsdfSampler {
public:
    EsdfSampler() = default;

    void setField(const ObstacleField* field) {
        field_ = field;
    }

    void setBand(double band) {
        band_ = std::max(1e-3, band);
    }

    void setExclusion(const Vec3d& center, double radius) {
        exclusionCenter_ = center;
        exclusionRadius_ = std::max(0.0, radius);
        hasExclusion_ = exclusionRadius_ > 0.0 && center.allFinite();
    }

    void clearExclusion() {
        hasExclusion_ = false;
    }

    bool enabled() const {
        return field_ != nullptr && field_->ready();
    }

    bool sample(
        const Vec3d& position,
        Vec4d& linearization,
        double& distance
    ) const {
        distance = band_;
        linearization = Vec4d(band_, 0.0, 0.0, 0.0);
        if (!enabled() || !position.allFinite()) {
            return false;
        }
        if (hasExclusion_ && (position - exclusionCenter_).norm() < exclusionRadius_) {
            return false;
        }
        Vec4d raw;
        if (!field_->query(position, raw)) {
            return false;
        }
        const double clipped = std::clamp(raw[0], 0.0, band_);
        Vec3d gradient(raw[1], raw[2], raw[3]);
        const double norm = gradient.norm();
        if (norm > 1e-6) {
            gradient /= norm;
        } else {
            gradient.setZero();
        }
        distance = clipped;
        linearization = Vec4d(
            clipped, gradient.x(), gradient.y(), gradient.z());
        return true;
    }

private:
    const ObstacleField* field_{nullptr};
    double band_{1.5};
    Vec3d exclusionCenter_{Vec3d::Zero()};
    double exclusionRadius_{0.0};
    bool hasExclusion_{false};
};

} // arc