#pragma once

#include <base/filter.h>
#include <base/iarc.h>
#include <base/ros.h>

#include <manipulation/control/controller.h>
#include <manipulation/config/manipulation.h>
#include <manipulation/control/verifier.h>
#include <manipulation/control/safety.h>

#include <manipulation/tasks/profile.h>
#include <manipulation/tasks/factory.h>
#include <manipulation/tasks/script.h>
#include <manipulation/core/dynamics.h>
#include <manipulation/wrench/estimator.h>
#ifdef ARC_HAVE_WRENCH_MHE
#include <manipulation/wrench/mhe.h>
#endif

#include <arcmsgs/msg/esc_telemetry.hpp>
#include <arcmsgs/msg/grasp_command.hpp>
#include <arcmsgs/msg/grasp_state.hpp>
#include <arcmsgs/msg/lio_status.hpp>
#include <arcmsgs/msg/target_pose.hpp>
#include <arcmsgs/msg/uam_command.hpp>
#include <arcmsgs/msg/wrench_estimate.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

#include <cstdlib>
#include <iterator>

namespace arc {

class ManipulationNode {
public:
    ManipulationNode(rclcpp::Node::SharedPtr node)
        : node_(std::move(node))
    {
        loadParams_();
        initRos_();
    }

private:
    void loadParams_() {
        const std::string configFile = node_->declare_parameter<std::string>("config_file", "");
        if (configFile.empty()) {
            throw std::runtime_error("grasp node config_file parameter is required");
        }
        config_ = ManipulationConfig::loadFile(configFile);
        config_.robot.aircraftType = node_->declare_parameter<std::string>(
            "aircraft_type", config_.robot.aircraftType);
        config_.run.taskType = node_->declare_parameter<std::string>(
            "task_type", config_.run.taskType);
        const std::string lioStatusTopicOverride = node_->declare_parameter<std::string>(
            "lio_status_topic", "");
        if (!lioStatusTopicOverride.empty()) {
            config_.run.lioStatusTopic = lioStatusTopicOverride;
        }
        config_.validate();
        escThrustFilter_.configure(config_.wrench.sensorGeneral);
        RCLCPP_INFO(node_->get_logger(), "manipulation config file=%s\n%s",
            configFile.c_str(), config_.summary().c_str());

        RCLCPP_INFO(node_->get_logger(), "aircraft_type=%s", config_.robot.aircraftType.c_str());

        profile_ = TaskFactory::build(config_.run.taskType, config_.tasks);
        if (config_.robot.aircraftType == "full_act") {
            controller_ = std::make_unique<FullyActController>(config_);
        } else {
            controller_ = std::make_unique<UnderActController>(config_);
        }
        if (!controller_->initialize()) {
            throw std::runtime_error("grasp MPC initialization failed");
        }

        const WrenchConfig& wrench = config_.wrench;
        const WholeBodyParameters home = controller_->robotModel().wholeBodyParameters(
            config_.robot.arm.homeJoint, 0.0);
        wrenchEstimator_ = std::make_unique<WrenchEstimator>(
            wrench, WrenchModel{home.mass, config_.robot.gravity, home.inertia});
#ifdef ARC_HAVE_WRENCH_MHE
        if (wrench.enabled && wrench.backend == "mhe") {
            mheEstimator_ = std::make_unique<MheWrenchEstimator>(
                wrench, controller_->robotModel());
            if (!mheEstimator_->initialize()) {
                throw std::runtime_error("wrench MHE solver initialization failed");
            }
            RCLCPP_INFO(node_->get_logger(), "wrench MHE estimator enabled");
        }
#else
        if (wrench.enabled && wrench.backend == "mhe") {
            throw std::runtime_error("wrench.backend=mhe requested but MHE solver is not built");
        }
#endif
        taskScript_ = std::make_unique<TaskScript>(std::move(profile_.skills), profile_.scriptConfig);
        verifier_ = std::make_unique<ObjectVerifier>(profile_.gripper, profile_.verify);
        safetyMonitor_ = std::make_unique<SafetyMonitor>(
            config_.safety, controller_->robotModel(), config_.controller.goal);
    }
    void updatePayloadState_(bool objectSecured) {
        if (objectSecured && !payloadActive_) {
            controller_->setPayload(config_.robot.arm.payloadMass);
            payloadActive_ = true;
        } else if (payloadActive_ && std::isfinite(state_.gripper)
            && state_.gripper > config_.tasks.gripper.closedPosition) {
            controller_->setPayload(0.0);
            payloadActive_ = false;
        }
    }
    void initRos_() {
        const std::string imuTopic = node_->declare_parameter<std::string>("imu_topic", "sensor/imu_1");
        odomSub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "odom_world", 20,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom_(msg); });
        jointSub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 50,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) { onJoint_(msg); });
        imuSub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            imuTopic, 200,
            [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onImu_(msg); });
        escSub_ = node_->create_subscription<arcmsgs::msg::EscTelemetry>(
            "sensor/esc_telem", 50,
            [this](const arcmsgs::msg::EscTelemetry::SharedPtr msg) { onEsc_(msg); });
        targetSub_ = node_->create_subscription<arcmsgs::msg::TargetPose>(
            "perception/object_pose", 10,
            [this](const arcmsgs::msg::TargetPose::SharedPtr msg) { onTarget_(msg); });
        commandSub_ = node_->create_subscription<arcmsgs::msg::GraspCommand>(
            "grasp/command", 10,
            [this](const arcmsgs::msg::GraspCommand::SharedPtr msg) { onCommand_(msg); });
        estopSub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "safety/estop", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) { emergencyStop_ = msg->data; });
        if (!config_.run.lioStatusTopic.empty()) {
            lioStatusSub_ = node_->create_subscription<arcmsgs::msg::LioStatus>(
                config_.run.lioStatusTopic, 10,
                [this](const arcmsgs::msg::LioStatus::SharedPtr msg) {
                    onLioStatus_(msg);
                });
            lioStatusEnabled_ = true;
        }

        uamCommandPub_ = node_->create_publisher<arcmsgs::msg::UamCommand>("control/uam_cmd", 10);
        statePub_ = node_->create_publisher<arcmsgs::msg::GraspState>("grasp/state", 10);
        eePosePub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("grasp/ee_pose", 10);
        wrenchEstPub_ = node_->create_publisher<arcmsgs::msg::WrenchEstimate>("grasp/wrench", 10);

        controlTimer_ = node_->create_wall_timer(
            std::chrono::duration<double>(1.0 / config_.run.controlRate),
            [this]() { controlTimerCallback_(); });
    }
    double stampOrNow_(const builtin_interfaces::msg::Time& stamp) const {
        if (stamp.sec == 0 && stamp.nanosec == 0) {
            return node_->now().seconds();
        }
        return rclcpp::Time(stamp).seconds();
    }
    void onImu_(const sensor_msgs::msg::Imu::SharedPtr msg) {
        const auto& linear = msg->linear_acceleration;
        const auto& angular = msg->angular_velocity;
        const Vec3d specificForce(linear.x, linear.y, linear.z);
        const Vec3d angularVelocity(angular.x, angular.y, angular.z);
        WrenchImuSample raw;
        raw.stamp = stampOrNow_(msg->header.stamp);
        raw.specificForceBody = specificForce;
        raw.angularVelocityBody = angularVelocity;
        raw.valid = true;
        WrenchImuSample processed;
        if (!imuPreprocessor_.update(raw, processed)) {
            return;
        }
        latestImuSample_ = processed;
        lastImuStamp_ = node_->now().seconds();
        hasImu_ = true;
    }
    void onEsc_(const arcmsgs::msg::EscTelemetry::SharedPtr msg) {
        std::array<double, 4> thrusts{{0.0, 0.0, 0.0, 0.0}};
        for (size_t i = 0; i < thrusts.size(); ++ i) {
            const double value = msg->thrust[i];
            if (!std::isfinite(value) || value < 0.0) {
                return;
            }
            thrusts[i] = value;
        }
        escThrusts_ = thrusts;
        escStamp_ = stampOrNow_(msg->header.stamp);
        lastEscReceipt_ = node_->now().seconds();
        hasEsc_ = msg->valid;
    }
    void onOdom_(const nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto& pose = msg->pose.pose;
        const auto& twist = msg->twist.twist;
        const Vec3d position(pose.position.x, pose.position.y, pose.position.z);
        const Vec3d velocity(twist.linear.x, twist.linear.y, twist.linear.z);
        const Vec3d angularVelocity(twist.angular.x, twist.angular.y, twist.angular.z);
        Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
        if (!position.allFinite() || !velocity.allFinite() || !angularVelocity.allFinite()
            || !orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-6) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "reject invalid odometry");
            return;
        }
        orientation.normalize();
        state_.position = position;
        state_.orientation = orientation;
        state_.velocity = velocity;
        state_.angularVelocity = angularVelocity;
        state_.stamp = stampOrNow_(msg->header.stamp);
        lastOdomReceipt_ = node_->now().seconds();
        hasOdom_ = true;
        if (latencyTrace_ && (++ latencyStateCount_ % 10 == 0)) {
            const double receiveTime = node_->now().seconds();
            const auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            std::fprintf(stderr, "LAT STATE_CTRL t=%.9f stamp=%.9f age=%.6f\n", nowNs * 1e-9, state_.stamp, receiveTime - state_.stamp);
        }
    }
    void onLioStatus_(const arcmsgs::msg::LioStatus::SharedPtr msg) {
        lastLioStatusReceipt_ = node_->now().seconds();
        lioStatusValid_ = msg->valid;
        lioStatusDegraded_ = msg->degraded;
        lioStatusReason_ = msg->reason;
    }
    void onJoint_(const sensor_msgs::msg::JointState::SharedPtr msg) {
        Vec4d jointPosition = state_.jointPosition;
        Vec4d jointVelocity = state_.jointVelocity;
        bool armComplete = true;
        const auto& jointNames = controller_->robotModel().jointNames();
        for (size_t i = 0; i < jointNames.size() && i < 4; ++ i) {
            const auto it = std::find(msg->name.begin(), msg->name.end(), jointNames[i]);
            if (it == msg->name.end()) {
                armComplete = false;
                continue;
            }
            const size_t index = static_cast<size_t>(std::distance(msg->name.begin(), it));
            if (index >= msg->position.size() || !std::isfinite(msg->position[index])) {
                armComplete = false;
                continue;
            }
            jointPosition[static_cast<int>(i)] = msg->position[index];
            if (index < msg->velocity.size() && std::isfinite(msg->velocity[index])) {
                jointVelocity[static_cast<int>(i)] = msg->velocity[index];
            }
        }

        double gripperSum = 0.0;
        double effortSum = 0.0;
        int gripperCount = 0;
        int effortCount = 0;
        const char* gripperNames[] = {"arm_lfinger_joint", "arm_rfinger_joint"};
        for (const char* name : gripperNames) {
            const auto it = std::find(msg->name.begin(), msg->name.end(), name);
            if (it == msg->name.end()) {
                continue;
            }
            const size_t index = static_cast<size_t>(std::distance(msg->name.begin(), it));
            if (index < msg->position.size() && std::isfinite(msg->position[index])) {
                gripperSum += msg->position[index]; ++ gripperCount;
            }
            if (index < msg->effort.size() && std::isfinite(msg->effort[index])) {
                effortSum += msg->effort[index]; ++ effortCount;
            }
        }
        if (gripperCount > 0) {
            state_.gripper = gripperSum / static_cast<double>(gripperCount);
        }
        if (effortCount > 0) {
            gripperEffort_ = effortSum / static_cast<double>(effortCount);
        }
        if (armComplete) {
            state_.jointPosition = jointPosition;
            state_.jointVelocity = jointVelocity;
            lastJointStamp_ = node_->now().seconds();
            hasJoint_ = true;
        }
    }
    void onTarget_(const arcmsgs::msg::TargetPose::SharedPtr msg) {
        const double now = node_->now().seconds();
        const std::string& frameId = msg->header.frame_id;
        const bool isBaseFrame = frameId == config_.run.baseFrame;
        const bool isWorldFrame = frameId == config_.run.worldFrame;
        if (!isBaseFrame && !isWorldFrame) { ++ frameMismatchCount_;
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "reject target frame=%s expected=%s/%s total=%d",
                frameId.c_str(), config_.run.baseFrame.c_str(), config_.run.worldFrame.c_str(),
                frameMismatchCount_);
            targetReceived_ = false;
            return;
        }
        if (!hasOdom_) {
            targetReceived_ = false;
            return;
        }
        const double stamp = stampOrNow_(msg->header.stamp);
        if (!std::isfinite(stamp)) {
            targetReceived_ = false;
            return;
        }
        if (lastTarget_.stamp > 0.0 && stamp <= lastTarget_.stamp + 1e-6) {
            return;
        }
        submitTarget_(parseTarget_(*msg, now, isBaseFrame, stamp), now, isBaseFrame);
    }
    TaskTarget parseTarget_(const arcmsgs::msg::TargetPose& msg, double now, bool isBaseFrame, double stamp) const {
        TaskTarget target;
        target.stamp = stamp;
        const Vec3d position(
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
        const Eigen::Quaterniond rawOrientation(
            msg.pose.orientation.w, msg.pose.orientation.x,
            msg.pose.orientation.y, msg.pose.orientation.z);
        const Vec3d linearVelocity(msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z);
        const Vec3d angularVelocity(msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z);
        const bool poseFinite = position.allFinite() && rawOrientation.coeffs().allFinite()
            && rawOrientation.squaredNorm() > 1e-6;
        const bool twistFinite = linearVelocity.allFinite() && angularVelocity.allFinite();
        const double rawAge = std::max(msg.age_s, now - stamp);
        const bool ageFinite = std::isfinite(rawAge);
        target.age = ageFinite ? std::max(0.0, rawAge) : 0.0;
        target.pose = poseFinite ? misc::poseFromXyzQuaternion(position, rawOrientation) : Eigen::Isometry3d::Identity();
        target.linearVelocity = twistFinite ? linearVelocity : Vec3d::Zero();
        target.angularVelocity = twistFinite ? angularVelocity : Vec3d::Zero();

        bool valid = msg.valid && poseFinite && twistFinite && ageFinite;
        double targetWorldZ = target.pose.translation().z();
        if (isBaseFrame && poseFinite) {
            const Mat3d rotation = state_.orientation.toRotationMatrix();
            targetWorldZ = (state_.position + rotation * target.pose.translation()).z();
        }
        target.valid = valid && targetWorldZ >= config_.run.minTargetZ;
        return target;
    }
    void submitTarget_(const TaskTarget& target, double now, bool isBaseFrame) {
        TaskTarget worldTarget = target;
        if (isBaseFrame && target.valid) {
            const Mat3d rotation = state_.orientation.toRotationMatrix();
            worldTarget = TaskTarget::fromBaseFrame(
                target, state_.position, rotation, state_.velocity,
                rotation * state_.angularVelocity, now);
            worldTarget.age = target.age;
        }
        if (target.valid) {
            const bool accepted = isBaseFrame
                ? controller_->setTargetBase(target)
                : controller_->setTarget(target, now);
            if (!accepted) {
                return;
            }
            lastTarget_ = target;
            lastTargetWorld_ = worldTarget;
            targetReceived_ = true;
            return;
        }
        TaskTarget invalid = target;
        invalid.valid = false;
        if (isBaseFrame) {
            controller_->setTargetBase(invalid);
        } else {
            controller_->setTarget(invalid, now);
        }
        if (lastTarget_.stamp <= 0.0) {
            lastTarget_ = target;
        }
        lastTarget_.valid = false;
        targetReceived_ = false;
    }
    void onCommand_(const arcmsgs::msg::GraspCommand::SharedPtr msg) {
        const double now = node_->now().seconds();
        switch (msg->command) {
            case arcmsgs::msg::GraspCommand::COMMAND_START: {
                taskScript_->start(msg->target_id, now);
                resetRuntimeState_();
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_RETRY: {
                taskScript_->retry(now);
                resetRuntimeState_();
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_ABORT: {
                taskScript_->abort(TaskResult::RETRYABLE, "operator abort");
                resetRuntimeState_();
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_HOME: {
                taskScript_->reset(now);
                resetRuntimeState_();
                break;
            }
            default: {
                break;
            }
        }
    }
    double targetAge_(double now) const {
        return lastTarget_.stamp > 0.0 ? std::max(0.0, now - lastTarget_.stamp) : 1e6;
    }
    void fillSafetyInput_(double now, double targetAge, SafetyInput& safetyInput) {
        safetyInput.now = now;
        safetyInput.odomStamp = lastOdomReceipt_;
        safetyInput.jointStamp = lastJointStamp_;
        safetyInput.hasState = hasOdom_ && hasJoint_;
        safetyInput.targetValid = targetReceived_ && lastTarget_.valid;
        safetyInput.targetAge = targetAge;
        safetyInput.solverStatus = controller_->solverStatus();
        safetyInput.solveTimeMs = controller_->solveTimeMs();
        safetyInput.state = state_;
        safetyInput.emergencyStop = emergencyStop_;
        if (!lioStatusEnabled_) {
            return;
        }
        const double lioStatusTimeout = config_.safety.lioStatusTimeout;
        const double statusAge = lastLioStatusReceipt_ < 0.0 ? 1e6 : now - lastLioStatusReceipt_;
        const bool lioDegraded = statusAge > lioStatusTimeout || lioStatusDegraded_ || !lioStatusValid_;
        if (!lioDegraded) {
            lioDegradedSince_ = -1.0;
            return;
        }
        if (lioDegradedSince_ < 0.0) {
            lioDegradedSince_ = now;
        }
        safetyInput.lioDegraded = true;
        safetyInput.lioDegradedFor = now - lioDegradedSince_;
        safetyInput.lioReason = statusAge > lioStatusTimeout ? "lio status timeout" : lioStatusReason_;
    }
    void resetTargetState_() {
        lastTarget_ = TaskTarget();
        lastTargetWorld_ = TaskTarget();
        targetReceived_ = false;
        frameMismatchCount_ = 0;
    }
    void resetRuntimeState_() {
        wrenchEstimator_->reset();
        imuPreprocessor_.reset();
        latestImuSample_ = WrenchImuSample();
        hasImu_ = false;
        lastImuStamp_ = -1.0;
        hasEsc_ = false;
        escFilterActive_ = false;
        escThrustFilter_.reset();
        lastEscReceipt_ = -1.0;
        escStamp_ = 0.0;
        escThrusts_.fill(0.0);
#ifdef ARC_HAVE_WRENCH_MHE
        if (mheEstimator_) {
            mheEstimator_->reset();
        }
        mheFallbackActive_ = false;
        lastMheState_ = 0;
#endif
        hasLastWrenchCommand_ = false;
        lastWrenchCommand_ = WrenchCommand();
        lastWrenchState_ = 0;
        hasLastAppliedWrench_ = false;
        lastAppliedWrench_ = WrenchEstimate();
        lastAppliedWrenchBackend_ = 0;
        lastAppliedWrenchSolveMs_ = 0.0;
        verifier_->reset();
        controller_->reset();
        safetyMonitor_->reset();
        payloadActive_ = false;
        const WholeBodyParameters home = controller_->robotModel().wholeBodyParameters(
            config_.robot.arm.homeJoint, 0.0);
        wrenchEstimator_->setModel(WrenchModel{home.mass, config_.robot.gravity, home.inertia});
        resetTargetState_();
        lioDegradedSince_ = -1.0;
        lastWarmUpTime_ = -1.0;
    }
    void updateWrenchEstimate_(double now, double measuredDt) {
        const TaskState taskState = taskScript_->state();
        const bool allowCalibration = taskState == TaskState::IDLE || taskState == TaskState::SEARCH;
        const WrenchCommand estimatorCommand = hasLastWrenchCommand_ ? lastWrenchCommand_ : WrenchCommand();
        const double payloadMass = payloadActive_ ? config_.robot.arm.payloadMass : 0.0;
        const WholeBodyKinematics kinematics = controller_->robotModel().wholeBodyKinematics(
            state_.jointPosition, payloadMass);
        const WholeBodyParameters& model = kinematics.parameters;
        wrenchEstimator_->setModel(WrenchModel{model.mass, config_.robot.gravity, model.inertia});
#ifdef ARC_HAVE_WRENCH_MHE
        if (mheEstimator_) {
            mheEstimator_->setModelParameters(model.com, model.inertia, payloadMass);
        }
#endif
        const Vec3d comVelocityBody = kinematics.comJacobian * state_.jointVelocity;
        const Eigen::Quaterniond orientation = state_.orientation.normalized();
        UamState estimatorState = state_;
        estimatorState.position = state_.position + orientation * model.com;
        estimatorState.velocity = state_.velocity
            + orientation * (state_.angularVelocity.cross(model.com) + comVelocityBody);
        const Vec3d armTorque = controller_->armReactionTorque(state_);
        WrenchImuSample imuSample;
        if (hasImu_ && now - lastImuStamp_ <= config_.wrench.imuTimeout) {
            imuSample = latestImuSample_;
            imuSample.valid = true;
        }
        WrenchActuatorSample actuatorSample;
        if (hasEsc_ && now - lastEscReceipt_ <= config_.wrench.actuator.escTimeout) {
            if (!escFilterActive_) {
                escThrustFilter_.reset();
                escFilterActive_ = true;
            }
            const std::array<double, 4> filteredThrusts = escThrustFilter_.filter(escThrusts_);
            Vec4d thrusts;
            for (int i = 0; i < 4; ++ i) {
                thrusts[i] = filteredThrusts[static_cast<size_t>(i)];
            }
            const Vec6d wrench = controller_->robotModel().rotorWrench(thrusts, model.com);
            actuatorSample.stamp = escStamp_;
            actuatorSample.forceWorld = orientation * wrench.head<3>();
            actuatorSample.torqueBody = wrench.tail<3>();
            actuatorSample.valid = true;
        } else {
            escFilterActive_ = false;
        }
        const WrenchEstimate estimate = wrenchEstimator_->update(
            estimatorState, estimatorCommand, measuredDt, allowCalibration, armTorque,
            imuSample, actuatorSample);
        const int wrenchState = wrenchEstimator_->running() ? 2
            : (wrenchEstimator_->calibrating() ? 1 : (wrenchEstimator_->suspended() ? 3 : 0));
        if (wrenchState != lastWrenchState_) {
            const char* stateName = wrenchState == 2 ? "running"
                : (wrenchState == 1 ? "calibrating" : (wrenchState == 3 ? "suspended" : "stopped"));
            RCLCPP_INFO(node_->get_logger(), "wrench estimator %s", stateName);
            lastWrenchState_ = wrenchState;
        }
        WrenchEstimate applied = estimate;
        uint8_t appliedBackend = 0;
        double appliedSolveTimeMs = 0.0;
#ifdef ARC_HAVE_WRENCH_MHE
        applyMheEstimate_(estimatorCommand, measuredDt, applied, appliedBackend, appliedSolveTimeMs);
#endif
        controller_->setDisturbanceEstimate(applied);
        lastAppliedWrench_ = applied;
        lastAppliedWrenchBackend_ = appliedBackend;
        lastAppliedWrenchSolveMs_ = appliedSolveTimeMs;
        hasLastAppliedWrench_ = true;
    }
#ifdef ARC_HAVE_WRENCH_MHE
    void applyMheEstimate_(const WrenchCommand& estimatorCommand, double measuredDt,
        WrenchEstimate& applied, uint8_t& appliedBackend, double& appliedSolveTimeMs) {
        if (!mheEstimator_ || !mheEstimator_->initialized() || config_.wrench.backend != "mhe") {
            return;
        }
        WrenchMeasurement measurement;
        measurement.forceWorld = wrenchEstimator_->measurementForceWorld();
        measurement.angularVelocity = state_.angularVelocity;
        measurement.jointPosition = state_.jointPosition;
        measurement.jointVelocity = state_.jointVelocity;
        measurement.valid = hasOdom_ && hasJoint_ && wrenchEstimator_->measurementValid();
        Vec4d jointAcceleration = Vec4d::Zero();
        Vec3d actuatorTorque = Vec3d::Zero();
        if (hasLastWrenchCommand_) {
            actuatorTorque = estimatorCommand.torque;
            jointAcceleration = config_.robot.arm.commandAcceleration(lastWrenchCommand_.joint,
                state_.jointPosition, state_.jointVelocity);
        }
        const Vec3d gravityBase = state_.orientation.normalized().conjugate() * config_.robot.gravity;
        const WrenchEstimate mheEstimate = mheEstimator_->update(
            measurement, actuatorTorque, jointAcceleration, gravityBase, measuredDt);
        const bool mheUsable = mheEstimate.valid && mheEstimator_->healthy();
        if (mheUsable) {
            applied = mheEstimate;
            appliedBackend = 1;
            appliedSolveTimeMs = mheEstimator_->solveTimeMs();
            if (mheFallbackActive_) {
                RCLCPP_WARN(node_->get_logger(), "wrench MHE recovered; using MHE estimate");
                mheFallbackActive_ = false;
            }
        } else if (!mheFallbackActive_) {
            RCLCPP_WARN(node_->get_logger(),
                "wrench MHE %s; falling back to analytic estimator",
                mheEstimator_->healthy() ? "has no valid estimate" : "is unhealthy");
            mheFallbackActive_ = true;
        }
        const int mheState = mheEstimator_->healthy() ? (mheEstimate.valid ? 2 : 1) : 0;
        if (mheState != lastMheState_) {
            const char* stateName = mheState == 2 ? "running" : (mheState == 1 ? "starting" : "failed");
            RCLCPP_INFO(node_->get_logger(), "wrench MHE %s", stateName);
            lastMheState_ = mheState;
        }
    }
#endif
    void controlTimerCallback_() {
        if (!hasOdom_ || !hasJoint_) {
            return;
        }

        const double now = node_->now().seconds();
        const double stateStamp = state_.stamp;
        if (stateStamp > 1e-6) {
            if (lastControlStamp_ > 0.0 && stateStamp <= lastControlStamp_ + 1e-6) {
                return;
            }
            if (lastControlStamp_ > 0.0) {
                measuredDt_ = stateStamp - lastControlStamp_;
            }
            lastControlStamp_ = stateStamp;
        }
        if (!std::isfinite(measuredDt_) || !(measuredDt_ > 0.0)) {
            measuredDt_ = 1.0 / config_.run.controlRate;
        }
        const double measuredDt = measuredDt_;

        const double targetAge = targetAge_(now);
        const bool targetValid = targetReceived_ && lastTarget_.valid
            && targetAge <= config_.controller.goal.maxTargetAge;

        bool objectSecured = false;
        if (profile_.usesObjectVerifier) {
            ObjectVerifierInput verifierInput;
            verifierInput.now = now;
            verifierInput.targetValid = targetValid;
            verifierInput.targetPose = lastTargetWorld_.pose;
            verifierInput.gripperPosition = state_.gripper;
            verifierInput.gripperEffort = gripperEffort_;
            objectSecured = verifier_->update(verifierInput);
        }

        updatePayloadState_(objectSecured);

        if (config_.wrench.enabled) {
            updateWrenchEstimate_(now, measuredDt);
        }

        const SkillInput skillInput = makeSkillInput_(now, targetValid, objectSecured);
        SafetyInput safetyInput;
        fillSafetyInput_(now, targetAge, safetyInput);
        const SafetyOutput safety = safetyMonitor_->tick(safetyInput);
        if (safety.action != SafetyAction::OK) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 1000,
                "safety action=%d reason=%s", static_cast<int>(safety.action),
                safety.reason.c_str());
        }

        SkillOutput output;
        WrenchCommand command;
        output = runTaskControl_(controller_.get(), command, safety, skillInput, targetValid, now);
        lastWrenchCommand_ = command;
        hasLastWrenchCommand_ = true;
        publishUamCommand_(command);

        const bool warmUpState = output.state == TaskState::IDLE || output.state == TaskState::SEARCH;
        if (config_.mpc.warmup.enabled && warmUpState && !output.active && safety.action == SafetyAction::OK
            && now - lastOdomReceipt_ <= config_.mpc.warmup.maxStateAge && now - lastJointStamp_ <= config_.mpc.warmup.maxStateAge
            && now - lastWarmUpTime_ >= config_.mpc.warmup.interval) {
            controller_->warmUp(state_, measuredDt);
            lastWarmUpTime_ = now;
        }

        publishEndEffector_();
        publishState_(output);
    }
    TaskCommand makeTaskCommand_(const SkillOutput& output) const {
        TaskCommand task;
        task.gripper = output.gripper;
        task.approach = output.approach;
        task.eeOffset = output.eeOffset;
        task.latch = output.latch;
        task.goal = profile_.goal;
        return task;
    }
    SkillOutput runTaskControl_(TaskControllerBase* controller, WrenchCommand& command, const SafetyOutput& safety,
        const SkillInput& skillInput, bool targetValid, double now) {
        SkillOutput output;
        const auto hover = [&](double gripper) {
            command = controller->hoverCommand(state_, measuredDt_);
            command.gripper = gripper;
        };
        if (safety.action == SafetyAction::ABORT || safety.action == SafetyAction::LAND) {
            taskScript_->abort(TaskResult::FATAL, safety.reason);
            output = safetyOutput_(TaskState::ABORT, TaskResult::FATAL, safety.reason, profile_.gripper.open);
            hover(output.gripper);
            controller->clearCycleStatus();
        } else if (safety.action == SafetyAction::RECOVER) {
            output = safetyOutput_(TaskState::RECOVER, TaskResult::RETRYABLE, safety.reason,
                taskScript_->lastOutput().gripper);
            hover(output.gripper);
            if (config_.mpc.warmup.enabled && now - lastOdomReceipt_ <= config_.mpc.warmup.maxStateAge
                && now - lastJointStamp_ <= config_.mpc.warmup.maxStateAge) {
                const bool warmed = controller->warmUp(state_, measuredDt_);
                lastWarmUpTime_ = now;
                if (!warmed) {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                        "MPC recovery warmup failed");
                }
            }
        } else if (safety.action == SafetyAction::HOLD) {
            output = safetyOutput_(taskScript_->state(), TaskResult::RETRYABLE, safety.reason,
                taskScript_->lastOutput().gripper);
            hover(output.gripper);
            controller->clearCycleStatus();
        } else {
            output = taskScript_->tick(skillInput);
            bool solved = false;
            if (output.active && (targetValid || (output.latch == TargetLatchMode::HOLD && controller->hasLatchedTarget()))) {
                solved = controller->update(state_, now, measuredDt_, makeTaskCommand_(output), command);
            } else {
                controller->clearCycleStatus();
            }
            if (!solved) {
                hover(output.gripper);
            }
        }
        return output;
    }
    SkillOutput safetyOutput_(TaskState state, TaskResult result, const std::string& detail, double gripper) const {
        SkillOutput output;
        output.state = state;
        output.result = result;
        output.targetId = taskScript_->targetId();
        output.detail = detail;
        output.gripper = gripper;
        output.active = false;
        return output;
    }
    SkillInput makeSkillInput_(double now, bool targetValid, bool objectSecured) const {
        SkillInput input;
        input.now = now;
        input.targetValid = targetValid;
        input.targetPoseValid = targetValid || controller_->hasLatchedTarget();
        input.targetAge = targetAge_(now);
        input.objectSecured = objectSecured;
        if (input.targetPoseValid && lastTargetWorld_.pose.matrix().allFinite()) {
            input.targetPose.position = lastTargetWorld_.pose.translation();
            const Eigen::Quaterniond orientation(lastTargetWorld_.pose.linear());
            if (orientation.coeffs().allFinite() && orientation.squaredNorm() > 1e-6) {
                input.targetPose.orientation = orientation.normalized();
            }
        }
        const Pose tool = controller_->robotModel().forwardKinematics(state_, true);
        input.toolPose = tool;
        if (targetValid && taskScript_->lastOutput().active) {
            input.aligned = controller_->converged(state_, now, makeTaskCommand_(taskScript_->lastOutput()));
        }
        return input;
    }
    void publishEndEffector_() {
        const Pose ee = controller_->robotModel().forwardKinematics(state_, false);
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = node_->now();
        pose.header.frame_id = config_.run.worldFrame;
        pose.pose.position.x = ee.position.x();
        pose.pose.position.y = ee.position.y();
        pose.pose.position.z = ee.position.z();
        pose.pose.orientation.w = ee.orientation.w();
        pose.pose.orientation.x = ee.orientation.x();
        pose.pose.orientation.y = ee.orientation.y();
        pose.pose.orientation.z = ee.orientation.z();
        eePosePub_->publish(pose);
    }
    void publishUamCommand_(const WrenchCommand& command) {
        arcmsgs::msg::UamCommand message;
        message.header.stamp = node_->now();
        message.header.frame_id = config_.run.worldFrame;
        traceCommand_(message.header.stamp);
        message.force.x = command.force.x();
        message.force.y = command.force.y();
        message.force.z = command.force.z();
        message.torque.x = command.torque.x();
        message.torque.y = command.torque.y();
        message.torque.z = command.torque.z();
        fillArmMessage_(message, command);
        uamCommandPub_->publish(message);
    }
    static void fillArmMessage_(arcmsgs::msg::UamCommand& message, const WrenchCommand& command) {
        for (int i = 0; i < 4; ++ i) {
            message.arm_joint[i] = command.joint[i];
        }
        message.gripper = command.gripper;
    }
    void traceCommand_(const builtin_interfaces::msg::Time& stamp) {
        if (latencyTrace_ && (++ latencyCommandCount_ % 10 == 0)) {
            const auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            std::fprintf(stderr, "LAT CMD_CTRL t=%.9f stamp=%.9f\n", nowNs * 1e-9, rclcpp::Time(stamp).seconds());
        }
    }
    void publishState_(const SkillOutput& output) {
        arcmsgs::msg::GraspState message;
        message.header.stamp = node_->now();
        message.target_id = output.targetId;
        message.state = static_cast<uint8_t>(output.state);
        message.result = static_cast<uint8_t>(output.result);
        message.detail = output.detail;
        statePub_->publish(message);
        if (wrenchEstPub_ && config_.wrench.enabled && hasLastAppliedWrench_) {
            arcmsgs::msg::WrenchEstimate wrench;
            wrench.header.stamp = message.header.stamp;
            wrench.force_world.x = lastAppliedWrench_.forceWorld.x();
            wrench.force_world.y = lastAppliedWrench_.forceWorld.y();
            wrench.force_world.z = lastAppliedWrench_.forceWorld.z();
            wrench.torque_body.x = lastAppliedWrench_.torqueBody.x();
            wrench.torque_body.y = lastAppliedWrench_.torqueBody.y();
            wrench.torque_body.z = lastAppliedWrench_.torqueBody.z();
            wrench.valid = lastAppliedWrench_.valid;
            wrench.backend = lastAppliedWrenchBackend_;
            wrench.solve_time_ms = lastAppliedWrenchSolveMs_;
            wrenchEstPub_->publish(wrench);
        }
    }

    rclcpp::Node::SharedPtr node_;
    ManipulationConfig config_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSub_;
    rclcpp::Subscription<arcmsgs::msg::EscTelemetry>::SharedPtr escSub_;
    rclcpp::Subscription<arcmsgs::msg::TargetPose>::SharedPtr targetSub_;
    double lastWarmUpTime_{-1.0};
    rclcpp::Subscription<arcmsgs::msg::GraspCommand>::SharedPtr commandSub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estopSub_;
    rclcpp::Publisher<arcmsgs::msg::UamCommand>::SharedPtr uamCommandPub_;
    rclcpp::Publisher<arcmsgs::msg::GraspState>::SharedPtr statePub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr eePosePub_;
    rclcpp::TimerBase::SharedPtr controlTimer_;

    std::unique_ptr<TaskControllerBase> controller_;
    std::unique_ptr<TaskScript> taskScript_;
    std::unique_ptr<ObjectVerifier> verifier_;
    std::unique_ptr<SafetyMonitor> safetyMonitor_;
    rclcpp::Publisher<arcmsgs::msg::WrenchEstimate>::SharedPtr wrenchEstPub_;
    UamState state_;
    TaskTarget lastTarget_;
    TaskTarget lastTargetWorld_;
    TaskProfile profile_;

    double measuredDt_{0.01};
    double lastControlStamp_{-1.0};
    int frameMismatchCount_{0};
    bool payloadActive_{false};
    std::unique_ptr<WrenchEstimator> wrenchEstimator_;
    WrenchEstimate lastAppliedWrench_;
    bool hasLastAppliedWrench_{false};
    uint8_t lastAppliedWrenchBackend_{0};
    double lastAppliedWrenchSolveMs_{0.0};
    int lastWrenchState_{0};
#ifdef ARC_HAVE_WRENCH_MHE
    std::unique_ptr<MheWrenchEstimator> mheEstimator_;
    int lastMheState_{0};
    bool mheFallbackActive_{false};
#endif
    WrenchCommand lastWrenchCommand_;
    bool hasLastWrenchCommand_{false};
    bool hasOdom_{false};
    bool hasJoint_{false};
    bool targetReceived_{false};
    bool emergencyStop_{false};
    double lastOdomReceipt_{0.0};
    double lastJointStamp_{0.0};
    ImuWrenchPreprocessor imuPreprocessor_;
    WrenchImuSample latestImuSample_;
    double lastImuStamp_{-1.0};
    bool hasImu_{false};
    std::array<double, 4> escThrusts_{{0.0, 0.0, 0.0, 0.0}};
    Vec4Biquad escThrustFilter_;
    bool escFilterActive_{false};
    double escStamp_{0.0};
    double lastEscReceipt_{-1.0};
    bool hasEsc_{false};
    std::string lioStatusReason_;
    rclcpp::Subscription<arcmsgs::msg::LioStatus>::SharedPtr lioStatusSub_;
    bool lioStatusEnabled_{false};
    bool lioStatusValid_{false};
    bool lioStatusDegraded_{false};
    double lastLioStatusReceipt_{-1.0};
    double lioDegradedSince_{-1.0};
    double gripperEffort_{0.0};
    bool latencyTrace_{std::getenv("LATENCY_TRACE") != nullptr};
    uint64_t latencyCommandCount_{0};
    uint64_t latencyStateCount_{0};
};

} // arc
