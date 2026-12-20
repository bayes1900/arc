#pragma once

#include <tuple>
#include <base/iarc.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace arc {

class PointFilter {
public:
    double minRange{0.2};
    double maxRange{4.0};
    double minHeight{-1.0};
    double maxHeight{2.5};
    double pointResolution{0.1};
    int maxPoints{2500};

    size_t filter(
        const pcl::PointCloud<pcl::PointXYZ>& cloud,
        const Vec3d& sensorPosition,
        const Eigen::Quaterniond& sensorOrientation,
        bool cloudInWorld,
        pcl::PointCloud<pcl::PointXYZ>& filtered) const
    {
        filtered.clear();
        if (cloud.empty() || !sensorPosition.allFinite()) {
            return 0;
        }
        if (!cloudInWorld && (!sensorOrientation.coeffs().allFinite() || sensorOrientation.squaredNorm() < 1e-6)) {
            return 0;
        }
        filtered.reserve(std::min<int>(maxPoints, static_cast<int>(cloud.size())));
        std::set<std::tuple<int64_t, int64_t, int64_t>> visited;
        const double resolution = std::max(1e-3, pointResolution);
        const double resolutionInv = 1.0 / resolution;
        const Eigen::Quaterniond orientation = sensorOrientation.normalized();
        for (const auto& point : cloud.points) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                continue;
            }
            Vec3d position(point.x, point.y, point.z);
            if (!cloudInWorld) {
                position = sensorPosition + orientation * position;
            }
            if (position.z() < minHeight || position.z() > maxHeight) {
                continue;
            }
            const double range = (position - sensorPosition).norm();
            if (range < minRange || range > maxRange) {
                continue;
            }
            const int64_t ix = static_cast<int64_t>(std::floor(position.x() * resolutionInv));
            const int64_t iy = static_cast<int64_t>(std::floor(position.y() * resolutionInv));
            const int64_t iz = static_cast<int64_t>(std::floor(position.z() * resolutionInv));
            if (!visited.insert(std::make_tuple(ix, iy, iz)).second) {
                continue;
            }
            filtered.push_back(pcl::PointXYZ(
                static_cast<float>(position.x()),
                static_cast<float>(position.y()),
                static_cast<float>(position.z())
            ));
            if (static_cast<int>(filtered.size()) >= maxPoints) {
                break;
            }
        }
        return filtered.size();
    }

};

} // arc
