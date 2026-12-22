#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <Eigen/Dense>

namespace arc {

template <class T>
struct DependentFalse : std::false_type {};

template <class T>
inline void hashCombine(size_t& seed, const T& value) {
    if constexpr (sizeof(size_t) == 4) {
        seed ^= std::hash<T>{}(value) + 0x9e3779b9U + (seed << 6) + (seed >> 2);
    } else if constexpr (sizeof(size_t) == 8) {
        seed ^= std::hash<T>{}(value) + 0x9e3779b97f4a7c15LLU + (seed << 12) + (seed >> 4);
    } else {
        static_assert(DependentFalse<T>::value, "hashCombine not implemented");
    }
}

namespace misc {

inline int signum(int value) {
    return value == 0 ? 0 : (value < 0 ? -1 : 1);
}

inline double mod(double value, double modulus) {
    return std::fmod(std::fmod(value, modulus) + modulus, modulus);
}

inline double intbound(double s, double ds) {
    if (ds < 0.0) {
        return intbound(-s, -ds);
    }
    s = mod(s, 1.0);
    return (1.0 - s) / ds;
}

inline int floor(double v) {
    int i = static_cast<int>(v);
    return v < i ? i - 1 : i;
}

inline double logit(double v) {
    return log(v / (1.0 - v));
}

inline double sigmoid(double value, double threshold, double steepness) {
    return 1.0 / (1.0 + std::exp(-steepness * (value - threshold)));
}

inline bool belowThreshold(const Eigen::Vector3d& value, const Eigen::Vector3d& threshold) {
    return std::abs(value[0]) < threshold[0] && std::abs(value[1]) < threshold[1] && std::abs(value[2]) < threshold[2];
}

inline double normalizeAngle(double angle) {
    constexpr double pi = 3.14159265358979323846;
    while (angle > pi) {
        angle -= 2.0 * pi;
    }
    while (angle < -pi) {
        angle += 2.0 * pi;
    }
    return angle;
}

inline double pathLength(const std::vector<Eigen::Vector3d>& path) {
    double length = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++ i) {
        length += (path[i + 1] - path[i]).norm();
    }
    return length;
}

inline bool boxesOverlap(const Eigen::Vector3d& min1, const Eigen::Vector3d& max1, const Eigen::Vector3d& min2, const Eigen::Vector3d& max2) {
    return (min1.array() <= max2.array() + 1e-3).all() && (max1.array() >= min2.array() - 1e-3).all();
}

struct Vector3iHash {
    size_t operator()(const Eigen::Vector3i& index) const {
        size_t seed = 0;
        for (int i = 0; i < 3; ++ i) {
            seed ^= std::hash<int>()(index(i)) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        }
        return seed;
    }
};

inline Eigen::Isometry3d poseFromXyzRpy(const Eigen::Vector3d& xyz, double roll, double pitch, double yaw) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
        * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix()
        * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix();
    pose.translation() = xyz;
    return pose;
}

inline Eigen::Matrix3d rotationFromRpy(double roll, double pitch, double yaw) {
    return poseFromXyzRpy(Eigen::Vector3d::Zero(), roll, pitch, yaw).linear();
}

inline Eigen::Quaterniond quaternionFromRpy(double roll, double pitch, double yaw) {
    Eigen::Quaterniond quaternion(rotationFromRpy(roll, pitch, yaw));
    quaternion.normalize();
    return quaternion;
}

inline Eigen::Vector3d rpyFromQuaternion(const Eigen::Quaterniond& orientation) {
    const Eigen::Matrix3d rotation = orientation.normalized().toRotationMatrix();
    return Eigen::Vector3d(
        std::atan2(rotation(2, 1), rotation(2, 2)),
        std::asin(std::max(-1.0, std::min(1.0, -rotation(2, 0)))),
        std::atan2(rotation(1, 0), rotation(0, 0))
    );
}

inline Eigen::Isometry3d poseFromXyzQuaternion(const Eigen::Vector3d& xyz, const Eigen::Quaterniond& orientation) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = orientation.normalized().toRotationMatrix();
    pose.translation() = xyz;
    return pose;
}

inline Eigen::Vector3d rotationError(const Eigen::Matrix3d& desired, const Eigen::Matrix3d& current) {
    const Eigen::AngleAxisd delta(desired * current.transpose());
    if (std::abs(delta.angle()) < 1e-12) {
        return Eigen::Vector3d::Zero();
    }
    return delta.axis() * delta.angle();
}

inline void clampNorm(Eigen::Vector3d& vector, double maxNorm) {
    const double norm = vector.norm();
    if (maxNorm <= 0.0) {
        vector.setZero();
    } else if (norm > maxNorm && norm > 1e-12) {
        vector *= maxNorm / norm;
    }
}

inline bool isSymmetricPositiveDefinite(const Eigen::Matrix3d& matrix) {
    if (!matrix.allFinite() || !matrix.isApprox(matrix.transpose(), 1e-9)) {
        return false;
    }
    const Eigen::LLT<Eigen::Matrix3d> decomposition(matrix);
    return decomposition.info() == Eigen::Success;
}

inline double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

inline Eigen::Quaterniond advanceOrientation(
    const Eigen::Quaterniond& from,
    const Eigen::Quaterniond& to,
    double maxAngle
) {
    const Eigen::Quaterniond start = from.normalized();
    const Eigen::Quaterniond target = to.normalized();
    Eigen::Quaterniond error = start.conjugate() * target;
    if (error.w() < 0.0) {
        error.coeffs() *= -1.0;
    }
    const double angle = 2.0 * std::acos(
        std::max(-1.0, std::min(1.0, error.w())));
    if (angle <= maxAngle || angle < 1e-9) {
        return target;
    }
    if (maxAngle <= 0.0) {
        return start;
    }
    return (start * Eigen::Quaterniond::Identity().slerp(
        maxAngle / angle, error)).normalized();
}

inline double clampValue(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

inline double smoothStep(double elapsed, double duration) {
    if (duration <= 1e-6) {
        return 1.0;
    }
    const double fraction = std::clamp(elapsed / duration, 0.0, 1.0);
    return fraction * fraction * (3.0 - 2.0 * fraction);
}

inline double filterAlpha(double gain, double controlDt, double dt) {
    if (gain <= 0.0 || gain >= 1.0) {
        return 1.0;
    }
    const double timeConstant = -controlDt / std::log(1.0 - gain);
    return 1.0 - std::exp(-dt / timeConstant);
}

inline Eigen::Quaterniond normalizedQuaternion(const Eigen::Quaterniond& input) {
    const double norm = input.norm();
    if (!(norm > 1e-4) || !std::isfinite(norm)) {
        return Eigen::Quaterniond::Identity();
    }
    Eigen::Quaterniond result = input;
    result.coeffs() /= norm;
    if (result.w() < 0.0) {
        result.coeffs() *= -1.0;
    }
    return result;
}

inline Eigen::Quaterniond orientationFromForce(const Eigen::Vector3d& forceWorld, double yaw) {
    const Eigen::Vector3d bodyZ = forceWorld.normalized();
    Eigen::Vector3d bodyY = bodyZ.cross(Eigen::Vector3d(std::cos(yaw), std::sin(yaw), 0.0));
    if (bodyY.norm() < 1e-6) {
        const Eigen::Vector3d reference = std::abs(bodyZ.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
        bodyY = bodyZ.cross(reference);
    }
    bodyY.normalize();
    const Eigen::Vector3d bodyX = bodyY.cross(bodyZ);
    Eigen::Matrix3d rotation;
    rotation.col(0) = bodyX;
    rotation.col(1) = bodyY;
    rotation.col(2) = bodyZ;
    return Eigen::Quaterniond(rotation).normalized();
}

inline Eigen::Vector3d normalizedVector(const Eigen::Vector3d& value, const char* message) {
    if (!value.allFinite() || value.norm() <= 1e-6) {
        throw std::invalid_argument(message);
    }
    return Eigen::Vector3d(value.normalized());
}

inline Eigen::Vector3d parseVec3(const char* text) {
    std::istringstream stream(text != nullptr ? text : "0 0 0");
    Eigen::Vector3d value = Eigen::Vector3d::Zero();
    stream >> value.x() >> value.y() >> value.z();
    return value;
}

inline void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error("config validation: " + message);
    }
}

inline void requireFinite(double value, const std::string& name) {
    require(std::isfinite(value), name + " must be finite");
}

inline void requireVec3(const Eigen::Vector3d& value, const std::string& name) {
    require(value.allFinite(), name + " must be finite");
}

inline void requireVec4(const Eigen::Vector4d& value, const std::string& name) {
    require(value.allFinite(), name + " must be finite");
}

template<typename Derived> inline std::string vec3Text(const Eigen::MatrixBase<Derived>& value) {
    std::ostringstream out;
    out << "[" << value(0) << "," << value(1) << "," << value(2) << "]";
    return out.str();
}

inline std::string vec4Text(const Eigen::Vector4d& value) {
    std::ostringstream out;
    out << "[" << value[0] << "," << value[1] << "," << value[2] << "," << value[3] << "]";
    return out.str();
}

} // misc
} // arc
