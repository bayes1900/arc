#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/kinematics/kinematics.h>

#include <array>
#include <cmath>

namespace arc {

struct ArmLinkParams {
    double mass{0.1};
    Vec3d com{0.0, 0.0, -0.05};
    Vec3d inertia{1e-4, 1e-4, 1e-4};
};

struct ArmDynamicsParams {
    ArmDynamicsParams() {
        links[0].mass = 0.0946513;
        links[0].com = Vec3d(-0.00060232, 0.0, -0.0274497);
        links[0].inertia = Vec3d(2.57694e-5, 2.97780e-5, 1.58211e-5);
        links[1].mass = 0.153398;
        links[1].com = Vec3d(-0.00787947, -0.101518, 0.0185966);
        links[1].inertia = Vec3d(2.45379e-4, 3.77583e-5, 2.49521e-4);
        links[2].mass = 0.138295;
        links[2].com = Vec3d(-8.96112e-7, -0.0904166, 0.0194766);
        links[2].inertia = Vec3d(1.82884e-4, 2.32947e-5, 1.75198e-4);
        links[3].mass = 0.248342;
        links[3].com = Vec3d(-0.00606643, 0.0464541, 0.0189951);
        links[3].inertia = Vec3d(8.58285e-4, 8.50359e-4, 1.31958e-4);
    }
    std::array<ArmLinkParams, 4> links;
    Vec3d gravityWorld{0.0, 0.0, -9.81};
    Vec4d viscousFriction{Vec4d::Zero()};
    Vec4d coulombFriction{Vec4d::Zero()};
    double coulombEpsilon{1e-3};
};

class ArmDynamics {
public:
    explicit ArmDynamics(const ArmDynamicsParams& params = ArmDynamicsParams())
        : params_(params)
        , kinematics_(ArmParams())
    {}
    const ArmDynamicsParams& params() const {
        return params_;
    }
    void setParams(const ArmDynamicsParams& params) {
        params_ = params;
    }
    Eigen::Isometry3d linkPose(int index, const Vec4d& joint) const {
        Eigen::Isometry3d transform = kinematics_.baseToArmBase();
        for (int i = 0; i <= index; ++ i) {
            transform = transform * kinematics_.jointOrigin(i) * rotationZ_(joint[i]);
        }
        return transform;
    }
    Vec3d linkCenter(int index, const Vec4d& joint) const {
        return linkPose(index, joint) * params_.links[index].com;
    }
    Vec3d jointPosition(int index, const Vec4d& joint) const {
        Eigen::Isometry3d transform = kinematics_.baseToArmBase();
        for (int i = 0; i < index; ++ i) {
            transform = transform * kinematics_.jointOrigin(i) * rotationZ_(joint[i]);
        }
        return (transform * kinematics_.jointOrigin(index)).translation();
    }
    Vec3d jointAxis(int index, const Vec4d& joint) const {
        Eigen::Isometry3d transform = kinematics_.baseToArmBase();
        for (int i = 0; i < index; ++ i) {
            transform = transform * kinematics_.jointOrigin(i) * rotationZ_(joint[i]);
        }
        return (transform * kinematics_.jointOrigin(index)).linear() * Vec3d::UnitZ();
    }
    Eigen::Matrix<double, 3, 4> linkJacobian(int index, const Vec4d& joint) const {
        const Vec3d center = linkCenter(index, joint);
        Eigen::Matrix<double, 3, 4> jacobian = Eigen::Matrix<double, 3, 4>::Zero();
        for (int i = 0; i <= index; ++ i) {
            jacobian.col(i) = jointAxis(i, joint).cross(center - jointPosition(i, joint));
        }
        return jacobian;
    }
    Eigen::Matrix3d linkRotation(int index, const Vec4d& joint) const {
        return linkPose(index, joint).linear();
    }
    Eigen::Matrix<double, 3, 4> linkAngularJacobian(int index, const Vec4d& joint) const {
        Eigen::Matrix<double, 3, 4> jacobian = Eigen::Matrix<double, 3, 4>::Zero();
        for (int i = 0; i <= index; ++ i) {
            jacobian.col(i) = jointAxis(i, joint);
        }
        return jacobian;
    }
    Eigen::Matrix4d massMatrix(const Vec4d& joint) const {
        Eigen::Matrix4d matrix = Eigen::Matrix4d::Zero();
        for (int i = 0; i < 4; ++ i) {
            const Eigen::Matrix<double, 3, 4> jacobian = linkJacobian(i, joint);
            const Eigen::Matrix<double, 3, 4> angular = linkAngularJacobian(i, joint);
            const Eigen::Matrix3d rotation = linkRotation(i, joint);
            const Eigen::Matrix3d inertia = rotation * params_.links[i].inertia.asDiagonal() * rotation.transpose();
            matrix += params_.links[i].mass * jacobian.transpose() * jacobian;
            matrix += angular.transpose() * inertia * angular;
        }
        return matrix;
    }
    Vec4d gravityTorque(const Vec4d& joint, const Vec3d& gravityBase) const {
        Vec4d torque = Vec4d::Zero();
        for (int i = 0; i < 4; ++ i) {
            torque -= params_.links[i].mass * linkJacobian(i, joint).transpose() * gravityBase;
        }
        return torque;
    }
    Vec4d coriolis(const Vec4d& joint, const Vec4d& jointVelocity) const {
        const double step = 1e-4;
        Vec4d result = Vec4d::Zero();
        for (int i = 0; i < 4; ++ i) {
            Vec4d perturbation = Vec4d::Zero();
            perturbation[i] = step;
            const Eigen::Matrix4d plus = massMatrix(joint + perturbation);
            const Eigen::Matrix4d minus = massMatrix(joint - perturbation);
            const Eigen::Matrix4d derivative = (plus - minus) / (2.0 * step);
            result += derivative * jointVelocity * jointVelocity[i];
            double kineticPlus = 0.5 * jointVelocity.dot(plus * jointVelocity);
            double kineticMinus = 0.5 * jointVelocity.dot(minus * jointVelocity);
            result[i] -= (kineticPlus - kineticMinus) / (2.0 * step);
        }
        return result;
    }
    Vec4d friction(const Vec4d& jointVelocity) const {
        Vec4d result = Vec4d::Zero();
        for (int i = 0; i < 4; ++ i) {
            const double velocity = jointVelocity[i];
            result[i] = params_.viscousFriction[i] * velocity
                + params_.coulombFriction[i] * std::tanh(velocity / params_.coulombEpsilon);
        }
        return result;
    }
    Vec4d jointAcceleration(
        const Vec4d& joint,
        const Vec4d& jointVelocity,
        const Vec4d& jointTorque,
        const Vec3d& gravityBase
    ) const {
        const Eigen::Matrix4d matrix = massMatrix(joint);
        const Vec4d bias = coriolis(joint, jointVelocity) + gravityTorque(joint, gravityBase) + friction(jointVelocity);
        return matrix.ldlt().solve(jointTorque - bias);
    }
    Eigen::Matrix<double, 6, 1> reactionWrench(
        const Vec4d& joint,
        const Vec4d& jointVelocity,
        const Vec4d& jointAcceleration,
        const Vec3d& gravityBase
    ) const {
        Eigen::Matrix<double, 6, 1> wrench = Eigen::Matrix<double, 6, 1>::Zero();
        const double step = 1e-4;
        const Vec4d delta = step * jointVelocity;
        for (int i = 0; i < 4; ++ i) {
            const Eigen::Matrix<double, 3, 4> jacobian = linkJacobian(i, joint);
            const Eigen::Matrix<double, 3, 4> angular = linkAngularJacobian(i, joint);
            const Eigen::Matrix<double, 3, 4> jacobianPlus = linkJacobian(i, joint + delta);
            const Eigen::Matrix<double, 3, 4> jacobianMinus = linkJacobian(i, joint - delta);
            const Eigen::Matrix<double, 3, 4> angularPlus = linkAngularJacobian(i, joint + delta);
            const Eigen::Matrix<double, 3, 4> angularMinus = linkAngularJacobian(i, joint - delta);
            const Eigen::Matrix<double, 3, 4> jacobianRate = (jacobianPlus - jacobianMinus) / (2.0 * step);
            const Eigen::Matrix<double, 3, 4> angularRate = (angularPlus - angularMinus) / (2.0 * step);
            const Vec3d acceleration = jacobian * jointAcceleration + jacobianRate * jointVelocity;
            const Vec3d force = params_.links[i].mass * (acceleration - gravityBase);
            const Eigen::Matrix3d rotation = linkRotation(i, joint);
            const Eigen::Matrix3d inertia = rotation * params_.links[i].inertia.asDiagonal() * rotation.transpose();
            const Vec3d angularVelocity = angular * jointVelocity;
            const Vec3d angularAcceleration = angular * jointAcceleration + angularRate * jointVelocity;
            const Vec3d inertiaTorque = inertia * angularAcceleration
                + angularVelocity.cross(inertia * angularVelocity);
            const Vec3d center = linkCenter(i, joint);
            wrench.head<3>() -= force;
            wrench.tail<3>() -= center.cross(force) + inertiaTorque;
        }
        return wrench;
    }
private:
    static Eigen::Isometry3d rotationZ_(double angle) {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.linear() = Eigen::AngleAxisd(angle, Vec3d::UnitZ()).toRotationMatrix();
        return transform;
    }
    ArmDynamicsParams params_;
    UamKinematics kinematics_;
};

} // arc