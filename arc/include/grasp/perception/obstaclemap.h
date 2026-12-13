#pragma once

#include <grasp/core/obstaclefield.h>

#include <env/sdfmap.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>

namespace arc {

struct GraspMapConfig {
    std::string cloudTopic;
    std::string worldFrame{"world"};
    std::string sensorFrame{"base_link"};
    double updatePeriod{0.2};
    double maxCloudAge{0.5};
    double minRange{0.2};
    double maxRange{4.0};
    double minHeight{-1.0};
    double maxHeight{2.5};
    double pointResolution{0.1};
    int maxPoints{2500};
};

class GraspObstacleMap : public ObstacleField {
public:
    GraspObstacleMap(
        rclcpp::Node::SharedPtr node,
        const GraspMapConfig& config
    )
        : node_(std::move(node))
        , config_(config)
        , map_(node_)
    {
        cloudSub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
            config_.cloudTopic, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                onCloud_(msg);
            });
    }

    void update(
        const Vec3d& sensorPosition,
        const Eigen::Quaterniond& sensorOrientation
    ) {
        if (!hasCloud_ || !sensorPosition.allFinite()
            || !sensorOrientation.coeffs().allFinite()
            || sensorOrientation.squaredNorm() < 1e-6) {
            return;
        }
        const double now = node_->now().seconds();
        if (cloudSequence_ == lastCloudSequence_) {
            return;
        }
        if (lastCloudReceipt_ > 0.0
            && now - lastCloudReceipt_ > config_.maxCloudAge) {
            return;
        }
        if (lastUpdateTime_ > 0.0
            && now - lastUpdateTime_ < config_.updatePeriod) {
            return;
        }
        lastUpdateTime_ = now;
        lastCloudSequence_ = cloudSequence_;

        pcl::PointCloud<pcl::PointXYZ> filtered;
        filtered.reserve(std::min<int>(
            config_.maxPoints, static_cast<int>(cloud_.size())));
        std::unordered_set<uint64_t> visited;
        const double resolution = std::max(1e-3, config_.pointResolution);
        const double resolutionInv = 1.0 / resolution;
        const Eigen::Quaterniond orientation = sensorOrientation.normalized();
        for (const auto& point : cloud_.points) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y)
                || !std::isfinite(point.z)) {
                continue;
            }
            Vec3d position(point.x, point.y, point.z);
            if (!cloudInWorld_) {
                position = sensorPosition + orientation * position;
            }
            if (position.z() < config_.minHeight
                || position.z() > config_.maxHeight) {
                continue;
            }
            const double range = (position - sensorPosition).norm();
            if (range < config_.minRange || range > config_.maxRange) {
                continue;
            }
            const int64_t ix = static_cast<int64_t>(
                std::floor(position.x() * resolutionInv));
            const int64_t iy = static_cast<int64_t>(
                std::floor(position.y() * resolutionInv));
            const int64_t iz = static_cast<int64_t>(
                std::floor(position.z() * resolutionInv));
            const uint64_t key = hashVoxel_(ix, iy, iz);
            if (!visited.insert(key).second) {
                continue;
            }
            filtered.push_back(pcl::PointXYZ(
                static_cast<float>(position.x()),
                static_cast<float>(position.y()),
                static_cast<float>(position.z())));
            if (static_cast<int>(filtered.size()) >= config_.maxPoints) {
                break;
            }
        }
        if (filtered.empty()) {
            return;
        }
        map_.updateFramePoints(filtered, filtered.size(), sensorPosition);
        map_.updateESDF();
        pointCount_ = filtered.size();
        ready_ = true;
    }

    bool ready() const override {
        return ready_;
    }

    bool query(const Vec3d& position, Vec4d& linearization) const override {
        if (!ready_ || !position.allFinite()) {
            return false;
        }
        if (!map_.params().isInMap(position)) {
            return false;
        }
        Vec3d gradient;
        const double distance = map_.getDistWithGrad(position, gradient);
        if (!std::isfinite(distance) || !gradient.allFinite()) {
            return false;
        }
        linearization = Vec4d(
            distance, gradient.x(), gradient.y(), gradient.z());
        return true;
    }

    double cloudAge() const {
        if (!hasCloud_) {
            return std::numeric_limits<double>::infinity();
        }
        return std::max(0.0, node_->now().seconds() - lastCloudReceipt_);
    }

    size_t pointCount() const {
        return pointCount_;
    }

private:
    void onCloud_(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        const std::string& frame = msg->header.frame_id;
        if (!frame.empty() && frame != config_.worldFrame
            && frame != config_.sensorFrame) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "reject map cloud frame=%s expected=%s/%s",
                frame.c_str(), config_.worldFrame.c_str(),
                config_.sensorFrame.c_str());
            return;
        }
        pcl::fromROSMsg(*msg, cloud_);
        cloudInWorld_ = frame.empty() || frame == config_.worldFrame;
        lastCloudReceipt_ = node_->now().seconds();
        hasCloud_ = true;
        ++ cloudSequence_;
    }

    static uint64_t hashVoxel_(int64_t x, int64_t y, int64_t z) {
        const uint64_t hx = static_cast<uint64_t>(x) * 0x9E3779B185EBCA87ull;
        const uint64_t hy = static_cast<uint64_t>(y) * 0xC2B2AE3D27D4EB4Full;
        const uint64_t hz = static_cast<uint64_t>(z) * 0x165667B19E3779F9ull;
        return hx ^ (hy + (hz << 1));
    }

    rclcpp::Node::SharedPtr node_;
    GraspMapConfig config_;
    SdfMap map_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloudSub_;
    pcl::PointCloud<pcl::PointXYZ> cloud_;
    double lastCloudReceipt_{-1.0};
    double lastUpdateTime_{-1.0};
    uint64_t cloudSequence_{0};
    uint64_t lastCloudSequence_{0};
    size_t pointCount_{0};
    bool hasCloud_{false};
    bool cloudInWorld_{false};
    bool ready_{false};
};

} // arc