#pragma once

#include <algorithm>
#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/treefksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <tinyxml2.h>
#include <urdf/model.h>

namespace arc {

struct RotorParams {
    std::string name;
    Vec3d position{Vec3d::Zero()};
    Vec3d axis{Vec3d::UnitZ()};
    double km{0.0};
    double maxThrust{23.0};
};

struct WholeBodyParameters {
    double mass{0.0};
    Vec3d com{Vec3d::Zero()};
    Mat3d inertia{Mat3d::Identity()};
};

struct WholeBodyKinematics {
    WholeBodyParameters parameters;
    Eigen::Matrix<double, 3, 4> comJacobian{Eigen::Matrix<double, 3, 4>::Zero()};
};

struct ArmLinkInertia {
    double mass{0.0};
    Vec3d com{Vec3d::Zero()};
    Mat3d inertia{Mat3d::Zero()};
};

struct ArmKinematics {
    std::array<Vec3d, 4> jointPositions;
    std::array<Vec3d, 4> jointAxes;
    std::array<Eigen::Isometry3d, 4> linkPoses;
    Eigen::Isometry3d eePose{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d toolPose{Eigen::Isometry3d::Identity()};
};

class RobotModel {
public:
    RobotModel(const std::string& urdfPath) {
        if (urdfPath.empty()) {
            throw std::runtime_error("robot.description_file is required");
        }
        if (!urdf_.initFile(urdfPath)) {
            throw std::runtime_error("unable to load robot URDF: " + urdfPath);
        }
        if (!kdl_parser::treeFromUrdfModel(urdf_, tree_)) {
            throw std::runtime_error("unable to build KDL tree from URDF: " + urdfPath);
        }
        treeJoints_ = static_cast<int>(tree_.getNrOfJoints());
        loadArmJoints_(urdfPath);
        rootToBase_ = kdlFrameRoot_("base_link", Vec4d::Zero());
        initializeArmChainOffsets_();
        collectBodyInertias_(urdf_.getRoot(), jointNames_, 0);
        const ArmFrames zero = computeArmFrames_(Vec4d::Zero());
        buildLinkAttachments_(zero);
        initializeArmLinkInertias_();
        toolJointMask_ = jointMaskForLink_("tool_link");
        eeToTool_ = zero.eePose.inverse() * zero.toolPose;
        loadRotors_(urdfPath);
    }

public:
    const std::vector<RotorParams>& rotors() const {
        return rotors_;
    }
    Eigen::Matrix<double, 6, 4> rotorEffectiveness(const Vec3d& com) const {
        Eigen::Matrix<double, 6, 4> effectiveness = Eigen::Matrix<double, 6, 4>::Zero();
        if (rotors_.size() != 4U) {
            return effectiveness;
        }
        for (int i = 0; i < 4; ++ i) {
            const RotorParams& rotor = rotors_[static_cast<size_t>(i)];
            effectiveness.block<3, 1>(0, i) = rotor.axis;
            effectiveness.block<3, 1>(3, i) = (rotor.position - com).cross(rotor.axis) - rotor.km * rotor.axis;
        }
        return effectiveness;
    }
    Vec6d rotorWrench(const Vec4d& thrusts, const Vec3d& com) const {
        return rotorEffectiveness(com) * thrusts;
    }
    bool rotorThrusts(const Vec6d& wrench, const Vec3d& com, Vec4d& thrusts) const {
        const Eigen::Matrix<double, 6, 4> effectiveness = rotorEffectiveness(com);
        const Eigen::Matrix4d normal = effectiveness.transpose() * effectiveness;
        if (!normal.allFinite() || std::abs(normal.determinant()) <= 1e-12) {
            return false;
        }
        const Eigen::LDLT<Eigen::Matrix4d> decomposition(normal);
        if (decomposition.info() != Eigen::Success) {
            return false;
        }
        const Vec4d solved = decomposition.solve(effectiveness.transpose() * wrench);
        if (!solved.allFinite()) {
            return false;
        }
        thrusts = solved;
        return true;
    }
    bool projectWrench(const WrenchCommand& command, const Vec3d& com, const Eigen::Quaterniond& orientation, WrenchCommand& projected) const {
        Eigen::Quaterniond normalized = orientation;
        if (!normalized.coeffs().allFinite() || normalized.squaredNorm() < 1e-9) {
            normalized = Eigen::Quaterniond::Identity();
        } else {
            normalized.normalize();
        }
        Vec6d target = Vec6d::Zero();
        target.head<3>() = normalized.conjugate() * command.force;
        target.tail<3>() = command.torque;
        Vec4d thrusts = Vec4d::Zero();
        if (!rotorThrusts(target, com, thrusts)) {
            return false;
        }
        for (int i = 0; i < 4; ++ i) {
            thrusts[i] = std::clamp(thrusts[i], 0.0, rotors_[static_cast<size_t>(i)].maxThrust);
        }
        const Vec6d wrench = rotorWrench(thrusts, com);
        projected = command;
        projected.force = normalized * wrench.head<3>();
        projected.torque = wrench.tail<3>();
        return true;
    }
    const std::array<std::string, 4>& jointNames() const {
        return jointNames_;
    }
    const Vec4d& jointMin() const {
        return jointMin_;
    }
    const Vec4d& jointMax() const {
        return jointMax_;
    }
    const Vec4d& jointVelocityLimits() const {
        return jointVelMax_;
    }
    const Eigen::Isometry3d& eeToTool() const {
        return eeToTool_;
    }
    double totalMass() const {
        return totalMass_;
    }
    Eigen::Isometry3d linkFrame(const std::string& linkName, const Vec4d& joint) const {
        if (linkName == "base_link") {
            return Eigen::Isometry3d::Identity();
        }
        if (linkName == "ee_link") {
            return baseToEe(joint);
        }
        if (linkName == "tool_link") {
            return baseToTool(joint);
        }
        for (int i = 0; i < 4; ++ i) {
            if (armLinkNames_[static_cast<size_t>(i)] == linkName) {
                return linkPose(i, joint);
            }
        }
        const auto attachment = linkAttachments_.find(linkName);
        if (attachment == linkAttachments_.end()) {
            throw std::runtime_error("unknown robot link: " + linkName);
        }
        if (attachment->second.carrierArmIndex < 0) {
            return attachment->second.relativePose;
        }
        return computeArmFrames_(joint).linkPoses[static_cast<size_t>(attachment->second.carrierArmIndex)]
            * attachment->second.relativePose;
    }
    Eigen::Isometry3d baseToEe(const Vec4d& joint) const {
        return computeArmFrames_(joint).eePose;
    }
    Eigen::Isometry3d baseToTool(const Vec4d& joint) const {
        return computeArmFrames_(joint).toolPose;
    }
    Eigen::Isometry3d linkPose(int index, const Vec4d& joint) const {
        return computeArmFrames_(joint).linkPoses[static_cast<size_t>(index)];
    }
    Vec3d jointPosition(int index, const Vec4d& joint) const {
        return computeArmFrames_(joint).jointPositions[static_cast<size_t>(index)];
    }
    Vec3d jointAxis(int index, const Vec4d& joint) const {
        return computeArmFrames_(joint).jointAxes[static_cast<size_t>(index)];
    }
    ArmKinematics armKinematics(const Vec4d& joint) const {
        const ArmFrames frames = computeArmFrames_(joint);
        ArmKinematics result;
        result.jointPositions = frames.jointPositions;
        result.jointAxes = frames.jointAxes;
        result.linkPoses = frames.linkPoses;
        result.eePose = frames.eePose;
        result.toolPose = frames.toolPose;
        return result;
    }
    Eigen::Matrix<double, 6, 4> jacobian(const Vec4d& joint) const {
        const ArmFrames frames = computeArmFrames_(joint);
        Eigen::Matrix<double, 6, 4> result;
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            result.block<3, 1>(0, i) = frames.jointAxes[index].cross(frames.eePose.translation() - frames.jointPositions[index]);
            result.block<3, 1>(3, i) = frames.jointAxes[index];
        }
        return result;
    }
    Pose forwardKinematics(const UamState& state, bool tool) const {
        const Eigen::Isometry3d basePose = misc::poseFromXyzQuaternion(state.position, state.orientation);
        const ArmFrames frames = computeArmFrames_(state.jointPosition);
        const Eigen::Isometry3d endPose = basePose * (tool ? frames.eePose * eeToTool_ : frames.eePose);
        Pose pose;
        pose.position = endPose.translation();
        pose.orientation = Eigen::Quaterniond(endPose.linear());
        pose.orientation.normalize();
        return pose;
    }
    Eigen::Matrix<double, 6, 4> jacobian(const UamState& state, bool tool) const {
        Eigen::Matrix<double, 6, 4> result = jacobian(state.jointPosition);
        if (tool) {
            const ArmFrames frames = computeArmFrames_(state.jointPosition);
            const Vec3d r = frames.eePose.linear() * eeToTool_.translation();
            for (int i = 0; i < 4; ++ i) {
                const Vec3d angular = result.block<3, 1>(3, i);
                result.block<3, 1>(0, i) += angular.cross(r);
            }
        }
        const Mat3d rotation = state.orientation.normalized().toRotationMatrix();
        result.block<3, 4>(0, 0) = rotation * result.block<3, 4>(0, 0);
        result.block<3, 4>(3, 0) = rotation * result.block<3, 4>(3, 0);
        return result;
    }
    WholeBodyKinematics wholeBodyKinematics(const Vec4d& joint, double payloadMass) const {
        return computeWholeBody_(joint, payloadMass);
    }
    WholeBodyParameters wholeBodyParameters(const Vec4d& joint, double payloadMass) const {
        return computeWholeBody_(joint, payloadMass).parameters;
    }
    Eigen::Matrix<double, 3, 4> wholeBodyComJacobian(const Vec4d& joint, double payloadMass) const {
        return computeWholeBody_(joint, payloadMass).comJacobian;
    }
    std::array<ArmLinkInertia, 4> armLinkInertias() const {
        return armLinkInertias_;
    }

private:
    struct ArmFrames {
        std::array<Vec3d, 4> jointPositions;
        std::array<Vec3d, 4> jointAxes;
        std::array<Eigen::Isometry3d, 4> linkPoses;
        Eigen::Isometry3d eePose{Eigen::Isometry3d::Identity()};
        Eigen::Isometry3d toolPose{Eigen::Isometry3d::Identity()};
    };
    struct BodyInertia {
        std::string link;
        double mass{0.0};
        Vec3d com{Vec3d::Zero()};
        Mat3d inertiaLink{Mat3d::Zero()};
        uint8_t jointMask{0};
        int carrierArmIndex{-1};
        Eigen::Isometry3d relativePose{Eigen::Isometry3d::Identity()};
    };
    struct LinkAttachment {
        int carrierArmIndex{-1};
        Eigen::Isometry3d relativePose{Eigen::Isometry3d::Identity()};
    };
    void loadArmJoints_(const std::string& urdfPath) {
        std::vector<urdf::JointConstSharedPtr> chain;
        std::string current = "tool_link";
        while (current != "base_link") {
            const urdf::LinkConstSharedPtr link = urdf_.getLink(current);
            if (!link) {
                throw std::runtime_error("robot URDF missing link: " + current);
            }
            const urdf::JointConstSharedPtr joint = link->parent_joint;
            if (!joint) {
                throw std::runtime_error("robot URDF link is not connected to base_link: " + current);
            }
            if (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS) {
                chain.push_back(joint);
            } else if (joint->type != urdf::Joint::FIXED) {
                throw std::runtime_error("robot URDF contains unsupported non-fixed joint: " + joint->name);
            }
            current = joint->parent_link_name;
        }
        std::reverse(chain.begin(), chain.end());
        if (chain.size() != 4U) {
            throw std::runtime_error("robot URDF must contain 4 actuated arm joints: " + urdfPath);
        }
        for (int i = 0; i < 4; ++ i) {
            const urdf::JointConstSharedPtr& joint = chain[static_cast<size_t>(i)];
            jointNames_[static_cast<size_t>(i)] = joint->name;
            armLinkNames_[static_cast<size_t>(i)] = joint->child_link_name;
            const auto segment = tree_.getSegment(joint->child_link_name);
            if (segment == tree_.getSegments().end()) {
                throw std::runtime_error("KDL tree missing segment for joint: " + joint->name);
            }
            jointIndices_[i] = static_cast<int>(segment->second.q_nr);
            jointOriginTransforms_[i] = urdfPoseToEigen(joint->parent_to_joint_origin_transform);
            jointParentLinks_[i] = joint->parent_link_name;
            jointAxes_[i] = Vec3d(joint->axis.x, joint->axis.y, joint->axis.z);
            if (jointAxes_[i].norm() > 1e-9) {
                jointAxes_[i].normalize();
            } else {
                jointAxes_[i] = Vec3d::UnitZ();
            }
            if (!joint->limits || !(std::isfinite(joint->limits->velocity) && joint->limits->velocity > 0.0)) {
                throw std::runtime_error("robot URDF missing joint velocity limit: " + joint->name);
            }
            jointVelMax_[i] = joint->limits->velocity;
            if (joint->type == urdf::Joint::CONTINUOUS) {
                const bool finiteLimits = std::isfinite(joint->limits->lower)
                    && std::isfinite(joint->limits->upper)
                    && joint->limits->upper > joint->limits->lower;
                jointMin_[i] = finiteLimits ? joint->limits->lower : -__pi__;
                jointMax_[i] = finiteLimits ? joint->limits->upper : __pi__;
            } else {
                jointMin_[i] = joint->limits->lower;
                jointMax_[i] = joint->limits->upper;
                if (!(std::isfinite(jointMin_[i]) && std::isfinite(jointMax_[i])
                        && jointMax_[i] > jointMin_[i])) {
                    throw std::runtime_error("robot URDF joint limits invalid: " + joint->name);
                }
            }
        }
    }
    void initializeArmChainOffsets_() {
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            const std::string& parent = jointParentLinks_[index];
            int parentArm = -1;
            std::string current = parent;
            while (true) {
                if (current == "base_link") {
                    break;
                }
                bool matched = false;
                for (int j = 0; j < i; ++ j) {
                    if (current == armLinkNames_[static_cast<size_t>(j)]) {
                        parentArm = j;
                        matched = true;
                        break;
                    }
                }
                if (matched) {
                    break;
                }
                const urdf::LinkConstSharedPtr link = urdf_.getLink(current);
                if (!link || !link->parent_joint) {
                    throw std::runtime_error("robot URDF arm chain is not connected to base_link: " + parent);
                }
                current = link->parent_joint->parent_link_name;
            }
            parentArmIndices_[index] = parentArm;
            const Eigen::Isometry3d parentZero = baseFrameAtZeroKdl_(parent);
            parentOffsets_[index] = parentArm < 0
                ? parentZero
                : baseFrameAtZeroKdl_(armLinkNames_[static_cast<size_t>(parentArm)]).inverse() * parentZero;
        }
        const Eigen::Isometry3d lastLinkZero = baseFrameAtZeroKdl_(armLinkNames_[3]);
        armEndToEe_ = lastLinkZero.inverse() * baseFrameAtZeroKdl_("ee_link");
        armEndToTool_ = lastLinkZero.inverse() * baseFrameAtZeroKdl_("tool_link");
    }
    void collectBodyInertias_(
        const urdf::LinkConstSharedPtr& link,
        const std::array<std::string, 4>& jointNames,
        uint8_t activeJoints
    ) {
        if (!link) {
            return;
        }
        if (link->inertial && link->inertial->mass > 0.0) {
            BodyInertia body;
            body.link = link->name;
            body.mass = link->inertial->mass;
            const Eigen::Isometry3d origin = urdfPoseToEigen(link->inertial->origin);
            body.com = origin.translation();
            Mat3d inertiaLink;
            inertiaLink << link->inertial->ixx, link->inertial->ixy, link->inertial->ixz,
                link->inertial->ixy, link->inertial->iyy, link->inertial->iyz,
                link->inertial->ixz, link->inertial->iyz, link->inertial->izz;
            const Mat3d rotation = origin.linear();
            body.inertiaLink = rotation * inertiaLink * rotation.transpose();
            body.jointMask = activeJoints;
            bodies_.push_back(body);
        }
        for (const auto& joint : link->child_joints) {
            if (!joint) {
                continue;
            }
            const urdf::LinkConstSharedPtr child = urdf_.getLink(joint->child_link_name);
            uint8_t nextJoints = activeJoints;
            for (int k = 0; k < 4; ++ k) {
                if (joint->name == jointNames[static_cast<size_t>(k)]) {
                    nextJoints |= static_cast<uint8_t>(1u << static_cast<unsigned>(k));
                }
            }
            collectBodyInertias_(child, jointNames, nextJoints);
        }
    }
    uint8_t jointMaskForLink_(const std::string& linkName) const {
        uint8_t result = 0;
        std::string current = linkName;
        while (!current.empty()) {
            const urdf::LinkConstSharedPtr link = urdf_.getLink(current);
            if (!link || !link->parent_joint) {
                break;
            }
            for (int k = 0; k < 4; ++ k) {
                if (link->parent_joint->name == jointNames_[static_cast<size_t>(k)]) {
                    result |= static_cast<uint8_t>(1u << static_cast<unsigned>(k));
                }
            }
            current = link->parent_joint->parent_link_name;
        }
        return result;
    }
    static int highestJointIndex_(uint8_t mask) {
        for (int index = 3; index >= 0; -- index) {
            if ((mask & static_cast<uint8_t>(1u << static_cast<unsigned>(index))) != 0) {
                return index;
            }
        }
        return -1;
    }
    void collectLinkNames_(const urdf::LinkConstSharedPtr& link, std::vector<std::string>& names) const {
        if (!link) {
            return;
        }
        names.push_back(link->name);
        for (const auto& joint : link->child_joints) {
            if (!joint) {
                continue;
            }
            collectLinkNames_(urdf_.getLink(joint->child_link_name), names);
        }
    }
    void buildLinkAttachments_(const ArmFrames& zero) {
        std::vector<std::string> names;
        collectLinkNames_(urdf_.getRoot(), names);
        const std::string rootName = urdf_.getRoot() ? urdf_.getRoot()->name : "";
        for (const std::string& name : names) {
            const int carrier = highestJointIndex_(jointMaskForLink_(name));
            LinkAttachment attachment;
            attachment.carrierArmIndex = carrier;
            if (carrier >= 0 && name == armLinkNames_[static_cast<size_t>(carrier)]) {
                attachment.relativePose = Eigen::Isometry3d::Identity();
            } else {
                const Eigen::Isometry3d zeroBasePose = name == rootName
                    ? rootToBase_.inverse()
                    : baseFrameAtZeroKdl_(name);
                attachment.relativePose = carrier < 0
                    ? zeroBasePose
                    : zero.linkPoses[static_cast<size_t>(carrier)].inverse() * zeroBasePose;
            }
            linkAttachments_[name] = attachment;
        }
        for (BodyInertia& body : bodies_) {
            const auto attachment = linkAttachments_.find(body.link);
            if (attachment == linkAttachments_.end()) {
                throw std::runtime_error("robot URDF body link missing: " + body.link);
            }
            body.carrierArmIndex = attachment->second.carrierArmIndex;
            body.relativePose = attachment->second.relativePose;
        }
    }
    void initializeArmLinkInertias_() {
        totalMass_ = 0.0;
        armLinkInertias_.fill(ArmLinkInertia{});
        for (const BodyInertia& body : bodies_) {
            totalMass_ += body.mass;
            const int carrier = highestJointIndex_(body.jointMask);
            if (carrier < 0) {
                continue;
            }
            const Vec3d bodyCenter = body.relativePose * body.com;
            const Mat3d bodyRotation = body.relativePose.linear();
            const Mat3d bodyInertia = bodyRotation * body.inertiaLink * bodyRotation.transpose();
            ArmLinkInertia& link = armLinkInertias_[static_cast<size_t>(carrier)];
            if (link.mass <= 0.0) {
                link.mass = body.mass;
                link.com = bodyCenter;
                link.inertia = bodyInertia;
                continue;
            }
            const double total = link.mass + body.mass;
            const Vec3d combinedCom = (link.mass * link.com + body.mass * bodyCenter) / total;
            const Vec3d oldOffset = link.com - combinedCom;
            const Vec3d newOffset = bodyCenter - combinedCom;
            link.inertia += link.mass * (oldOffset.squaredNorm() * Mat3d::Identity()
                    - oldOffset * oldOffset.transpose())
                + bodyInertia + body.mass * (newOffset.squaredNorm() * Mat3d::Identity()
                    - newOffset * newOffset.transpose());
            link.mass = total;
            link.com = combinedCom;
        }
    }
    Eigen::Isometry3d bodyFrame_(const BodyInertia& body, const ArmFrames& frames) const {
        if (body.carrierArmIndex < 0) {
            return body.relativePose;
        }
        return frames.linkPoses[static_cast<size_t>(body.carrierArmIndex)] * body.relativePose;
    }
    ArmFrames computeArmFrames_(const Vec4d& joint) const {
        ArmFrames frames;
        for (int i = 0; i < 4; ++ i) {
            const size_t index = static_cast<size_t>(i);
            const int parentArm = parentArmIndices_[index];
            const Eigen::Isometry3d parentPose = parentArm < 0
                ? parentOffsets_[index]
                : frames.linkPoses[static_cast<size_t>(parentArm)] * parentOffsets_[index];
            const Eigen::Isometry3d jointOriginPose = parentPose * jointOriginTransforms_[index];
            frames.jointPositions[index] = jointOriginPose.translation();
            frames.jointAxes[index] = jointOriginPose.linear() * jointAxes_[index];
            const Mat3d rotation = Eigen::AngleAxisd(joint[i], jointAxes_[index]).toRotationMatrix();
            frames.linkPoses[index].linear() = jointOriginPose.linear() * rotation;
            frames.linkPoses[index].translation() = jointOriginPose.translation();
        }
        frames.eePose = frames.linkPoses[3] * armEndToEe_;
        frames.toolPose = frames.linkPoses[3] * armEndToTool_;
        return frames;
    }
    WholeBodyKinematics computeWholeBody_(const Vec4d& joint, double payloadMass) const {
        const ArmFrames frames = computeArmFrames_(joint);
        const double mass = payloadMass > 1e-9 ? payloadMass : 0.0;
        double totalMass = 0.0;
        Vec3d firstMoment = Vec3d::Zero();
        for (const BodyInertia& body : bodies_) {
            const Eigen::Isometry3d frame = bodyFrame_(body, frames);
            totalMass += body.mass;
            firstMoment += body.mass * (frame * body.com);
        }
        if (mass > 0.0) {
            totalMass += mass;
            firstMoment += mass * frames.toolPose.translation();
        }
        const Vec3d com = totalMass > 1e-9 ? Vec3d(firstMoment / totalMass) : Vec3d::Zero();
        Mat3d inertia = Mat3d::Zero();
        Eigen::Matrix<double, 3, 4> comJacobian = Eigen::Matrix<double, 3, 4>::Zero();
        for (const BodyInertia& body : bodies_) {
            const Eigen::Isometry3d frame = bodyFrame_(body, frames);
            const Vec3d center = frame * body.com;
            const Mat3d rotation = frame.linear();
            const Mat3d bodyInertia = rotation * body.inertiaLink * rotation.transpose();
            const Vec3d d = center - com;
            inertia += bodyInertia + body.mass * (d.squaredNorm() * Mat3d::Identity() - d * d.transpose());
            if (totalMass <= 1e-9) {
                continue;
            }
            for (int k = 0; k < 4; ++ k) {
                if ((body.jointMask & static_cast<uint8_t>(1u << static_cast<unsigned>(k))) != 0) {
                    comJacobian.col(k) += (body.mass / totalMass) * frames.jointAxes[static_cast<size_t>(k)].cross(center - frames.jointPositions[static_cast<size_t>(k)]);
                }
            }
        }
        if (mass > 0.0) {
            const Vec3d center = frames.toolPose.translation();
            const Vec3d d = center - com;
            inertia += mass * (d.squaredNorm() * Mat3d::Identity() - d * d.transpose());
            if (totalMass > 1e-9) {
                for (int k = 0; k < 4; ++ k) {
                    if ((toolJointMask_ & static_cast<uint8_t>(1u << static_cast<unsigned>(k))) != 0) {
                        comJacobian.col(k) += (mass / totalMass) * frames.jointAxes[static_cast<size_t>(k)].cross(center - frames.jointPositions[static_cast<size_t>(k)]);
                    }
                }
            }
        }
        WholeBodyKinematics result;
        result.parameters.mass = totalMass;
        result.parameters.com = com;
        result.parameters.inertia = inertia;
        result.comJacobian = comJacobian;
        return result;
    }
    static Eigen::Isometry3d urdfPoseToEigen(const urdf::Pose& pose) {
        Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        pose.rotation.getRPY(roll, pitch, yaw);
        result.linear() = misc::rotationFromRpy(roll, pitch, yaw);
        result.translation() = Vec3d(pose.position.x, pose.position.y, pose.position.z);
        return result;
    }
    static Eigen::Isometry3d fromKdl_(const KDL::Frame& frame) {
        Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
        for (int row = 0; row < 3; ++ row) {
            for (int col = 0; col < 3; ++ col) {
                result.linear()(row, col) = frame.M(row, col);
            }
        }
        result.translation() = Vec3d(frame.p(0), frame.p(1), frame.p(2));
        return result;
    }
    Eigen::Isometry3d kdlFrameRoot_(const std::string& linkName, const Vec4d& joint) const {
        KDL::JntArray q = makeJointArray_(joint);
        KDL::Frame frame;
        KDL::TreeFkSolverPos_recursive solver(tree_);
        if (solver.JntToCart(q, frame, linkName) < 0) {
            throw std::runtime_error("KDL FK failed for link: " + linkName);
        }
        return fromKdl_(frame);
    }
    Eigen::Isometry3d baseFrameAtZeroKdl_(const std::string& linkName) const {
        return rootToBase_.inverse() * kdlFrameRoot_(linkName, Vec4d::Zero());
    }
    KDL::JntArray makeJointArray_(const Vec4d& joint) const {
        KDL::JntArray q(treeJoints_);
        q.data.setZero();
        for (int i = 0; i < 4; ++ i) {
            const int index = jointIndices_[i];
            if (index >= 0 && index < treeJoints_) {
                q(index) = joint[i];
            }
        }
        return q;
    }
    static Vec3d parseVec3(const char* text) {
        std::istringstream stream(text != nullptr ? text : "0 0 0");
        Vec3d value = Vec3d::Zero();
        stream >> value.x() >> value.y() >> value.z();
        return value;
    }
    void loadRotors_(const std::string& path) {
        tinyxml2::XMLDocument document;
        if (document.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
            throw std::runtime_error("unable to read robot URDF XML: " + path);
        }
        const tinyxml2::XMLElement* root = document.RootElement();
        if (root == nullptr) {
            throw std::runtime_error("robot URDF XML missing root element: " + path);
        }
        for (const tinyxml2::XMLElement* node = root->FirstChildElement("rotor"); node != nullptr;
             node = node->NextSiblingElement("rotor")) {
            RotorParams rotor;
            const char* name = node->Attribute("name");
            const char* link = node->Attribute("link");
            if (name == nullptr || link == nullptr) {
                throw std::runtime_error("robot URDF rotor missing name or link");
            }
            rotor.name = name;
            const urdf::LinkConstSharedPtr urdfLink = urdf_.getLink(link);
            if (!urdfLink || !urdfLink->parent_joint) {
                throw std::runtime_error("robot URDF rotor link invalid: " + std::string(link));
            }
            rotor.position = urdfPoseToEigen(urdfLink->parent_joint->parent_to_joint_origin_transform).translation();
            const char* axis = node->Attribute("axis");
            rotor.axis = parseVec3(axis);
            if (!rotor.axis.allFinite() || rotor.axis.norm() < 1e-9) {
                throw std::runtime_error("robot URDF rotor axis invalid: " + rotor.name);
            }
            rotor.axis.normalize();
            if (node->QueryDoubleAttribute("km", &rotor.km) == tinyxml2::XML_WRONG_ATTRIBUTE_TYPE || !std::isfinite(rotor.km)) {
                throw std::runtime_error("robot URDF rotor km invalid: " + rotor.name);
            }
            if (node->QueryDoubleAttribute("max_thrust", &rotor.maxThrust) == tinyxml2::XML_WRONG_ATTRIBUTE_TYPE || !std::isfinite(rotor.maxThrust) || rotor.maxThrust <= 0.0) {
                throw std::runtime_error("robot URDF rotor max_thrust invalid: " + rotor.name);
            }
            rotors_.push_back(rotor);
        }
    }

private:
    urdf::Model urdf_;
    KDL::Tree tree_;
    int treeJoints_{0};
    std::array<std::string, 4> jointNames_{};
    std::array<std::string, 4> armLinkNames_{};
    std::array<int, 4> jointIndices_{{0, 1, 2, 3}};
    Vec4d jointMin_{Vec4d::Zero()};
    Vec4d jointMax_{Vec4d::Zero()};
    Vec4d jointVelMax_{Vec4d::Zero()};
    Eigen::Isometry3d eeToTool_{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d rootToBase_{Eigen::Isometry3d::Identity()};
    std::array<Eigen::Isometry3d, 4> jointOriginTransforms_;
    std::array<Vec3d, 4> jointAxes_{};
    std::array<int, 4> parentArmIndices_{{-1, -1, -1, -1}};
    std::array<Eigen::Isometry3d, 4> parentOffsets_;
    Eigen::Isometry3d armEndToEe_{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d armEndToTool_{Eigen::Isometry3d::Identity()};
    uint8_t toolJointMask_{0};
    std::array<std::string, 4> jointParentLinks_;
    std::vector<BodyInertia> bodies_;
    std::unordered_map<std::string, LinkAttachment> linkAttachments_;
    std::array<ArmLinkInertia, 4> armLinkInertias_{};
    std::vector<RotorParams> rotors_;
    double totalMass_{0.0};
};

} // arc
