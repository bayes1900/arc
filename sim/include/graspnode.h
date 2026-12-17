#pragma once

#include <base/ros.h>

#include <grasp/control/attitudecontroller.h>
#include <grasp/control/graspcontroller.h>
#include <grasp/mission/graspmission.h>
#include <grasp/mission/graspverifier.h>
#include <grasp/mission/safety.h>
#include <grasp/skill/contactskill.h>
#include <grasp/skill/graspskill.h>
#include <grasp/skill/reachskill.h>
#include <grasp/skill/retreatskill.h>
#include <grasp/skill/taskscript.h>
#include <grasp/perception/obstaclemap.h>
#include <grasp/wrench/actuatorwrenchsource.h>
#include <grasp/wrench/armdynamics.h>
#include <grasp/wrench/wrenchestimator.h>
#ifdef ARC_HAVE_WRENCH_MHE
#include <grasp/wrench/mhewrenchestimator.h>
#endif

#include <arcmsgs/msg/actuator_wrench.hpp>
#include <arcmsgs/msg/attitude_command.hpp>
#include <arcmsgs/msg/grasp_command.hpp>
#include <arcmsgs/msg/grasp_state.hpp>
#include <arcmsgs/msg/lio_status.hpp>
#include <arcmsgs/msg/target_pose.hpp>
#include <arcmsgs/msg/task_status.hpp>
#include <arcmsgs/msg/uam_command.hpp>
#include <arcmsgs/msg/wrench_estimate.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace arc {

class GraspNode {
public:
    explicit GraspNode(rclcpp::Node::SharedPtr node)
        : node_(std::move(node))
    {
        loadParams_();
        initRos_();
    }

private:
    void loadParams_() {
        controlRate_ = node_->declare_parameter<double>("control_rate", 100.0);
        controlRate_ = std::max(controlRate_, 1.0);
        controlDt_ = 1.0 / controlRate_;
        maxControlStateAge_ = node_->declare_parameter<double>("max_control_state_age", 0.05);

        targetTimeout_ = node_->declare_parameter<double>("target_timeout", 0.5);
        minTargetZ_ = node_->declare_parameter<double>("min_target_z", 0.0);
        baseFrame_ = node_->declare_parameter<std::string>("base_frame", "base_link");
        worldFrame_ = node_->declare_parameter<std::string>("world_frame", "world");
        lioStatusTopic_ = node_->declare_parameter<std::string>("lio_status_topic", "");
        preGrasp_ = node_->declare_parameter<bool>("pre_grasp", true);
        mass_ = node_->declare_parameter<double>("mass", 4.3);
        hoverThrustScale_ = node_->declare_parameter<double>("hover_thrust_scale", 1.0);
        doneMpcHold_ = node_->declare_parameter<bool>("done_mpc_hold", false);
        taskType_ = node_->declare_parameter<std::string>("task_type", "grasp");
        toolMode_ = !taskType_.empty() && taskType_ != "grasp";
        toolReachOffset_ = node_->declare_parameter<double>("tool_reach_offset", 0.25);
        toolReachStableDuration_ = node_->declare_parameter<double>("tool_reach_stable_duration", 0.15);
        toolReachTimeout_ = node_->declare_parameter<double>("tool_reach_timeout", 10.0);
        toolContactDepth_ = node_->declare_parameter<double>("tool_contact_depth", 0.02);
        toolContactDuration_ = node_->declare_parameter<double>("tool_contact_duration", 0.5);
        toolContactStableDuration_ = node_->declare_parameter<double>("tool_contact_stable_duration", 0.1);
        toolContactHoldDuration_ = node_->declare_parameter<double>("tool_contact_hold_duration", 0.4);
        toolContactTimeout_ = node_->declare_parameter<double>("tool_contact_timeout", 6.0);
        toolContactAlongTolerance_ = node_->declare_parameter<double>("tool_contact_along_tolerance", 0.006);
        toolContactLateralTolerance_ = node_->declare_parameter<double>("tool_contact_lateral_tolerance", 0.025);
        toolContactRotationTolerance_ = node_->declare_parameter<double>("tool_contact_rotation_tolerance", 0.1);
        toolContactUseTaskSuccess_ = node_->declare_parameter<bool>("tool_contact_use_task_success", false);
        taskStatusTopic_ = node_->declare_parameter<std::string>("task_status_topic", "sim/task_status");
        toolRetreatDistance_ = node_->declare_parameter<double>("tool_retreat_distance", 0.25);
        toolRetreatDuration_ = node_->declare_parameter<double>("tool_retreat_duration", 1.0);
        toolTargetLostTimeout_ = node_->declare_parameter<double>("tool_target_lost_timeout", 0.5);
        const auto declareVec3 = [this](const std::string& name, const Vec3d& fallback) {
            const std::vector<double> values = node_->declare_parameter<std::vector<double>>(
                name, std::vector<double>{fallback.x(), fallback.y(), fallback.z()});
            if (values.size() != 3) {
                return fallback;
            }
            return Vec3d(values[0], values[1], values[2]);
        };
        pullLeverStartOffset_ = declareVec3("pull_lever_start_offset", Vec3d(0.0, 0.10, -0.09));
        pullLeverDirection_ = declareVec3("pull_lever_direction", Vec3d(0.0, -1.0, -0.4));
        pullLeverDistance_ = node_->declare_parameter<double>("pull_lever_distance", 0.30);
        pullLeverDuration_ = node_->declare_parameter<double>("pull_lever_duration", 3.0);
        pullLeverTimeout_ = node_->declare_parameter<double>("pull_lever_timeout", 12.0);
        pushSliderStartOffset_ = declareVec3("push_slider_start_offset", Vec3d(0.057, 0.0, -0.01));
        pushSliderDirection_ = declareVec3("push_slider_direction", Vec3d(-1.0, 0.0, 0.0));
        pushSliderDistance_ = node_->declare_parameter<double>("push_slider_distance", 1.02);
        pushSliderDuration_ = node_->declare_parameter<double>("push_slider_duration", 7.0);
        pushSliderTimeout_ = node_->declare_parameter<double>("push_slider_timeout", 15.0);

        jointNames_ = node_->declare_parameter<std::vector<std::string>>(
            "joint_names",
            std::vector<std::string>{
                "arm_link1_yaw_joint",
                "arm_link2_pitch_joint",
                "arm_link3_pitch_joint",
                "arm_link4_pitch_joint",
            });

        GraspControllerConfig config;
        config.mass = mass_;
        config.fullyAct.mass = mass_;
        config.comOffset = Vec3d(
            node_->declare_parameter<double>("com_offset_x", -0.0144),
            node_->declare_parameter<double>("com_offset_y", 0.0),
            node_->declare_parameter<double>("com_offset_z", -0.0438));

        config.hoverThrustScale = hoverThrustScale_;
        config.hoverPositionGain = node_->declare_parameter<double>("hover_position_gain", 4.0);
        config.hoverVelocityGain = node_->declare_parameter<double>("hover_velocity_gain", 2.0);
        config.hoverMaxAcceleration = node_->declare_parameter<double>("hover_max_acceleration", 6.0);
        config.hoverAttitudeGain = node_->declare_parameter<double>("hover_attitude_gain", 10.0);
        config.hoverRateGain = node_->declare_parameter<double>("hover_rate_gain", 3.0);
        config.hoverHoldHome = node_->declare_parameter<bool>("hover_hold_home", false);
        config.attitudeKi = node_->declare_parameter<double>("attitude_ki", 2.0);
        config.attitudeIntegralLimit = node_->declare_parameter<double>("attitude_integral_limit", 2.0);
        config.torqueBias = Vec3d(
            node_->declare_parameter<double>("torque_bias_x", 0.0),
            node_->declare_parameter<double>("torque_bias_y", 0.0),
            node_->declare_parameter<double>("torque_bias_z", 0.0));
        config.jointBias = Vec4d(
            node_->declare_parameter<double>("joint_bias_0", 0.0),
            node_->declare_parameter<double>("joint_bias_1", 0.0),
            node_->declare_parameter<double>("joint_bias_2", 0.0),
            node_->declare_parameter<double>("joint_bias_3", 0.0));
        config.underact.jointBias = config.jointBias;
        config.underact.jointMin = config.grasp.jointMin;
        config.underact.jointMax = config.grasp.jointMax;
        const std::vector<double> homeJoint = node_->declare_parameter<std::vector<double>>(
            "arm_home_joint", std::vector<double>{0.0, -0.4, 0.8, -0.4});
        for (size_t i = 0; i < 4 && i < homeJoint.size(); ++ i) {
            config.grasp.defaultJoint[static_cast<int>(i)] = homeJoint[i];
        }
        const std::string mpcBackend = node_->declare_parameter<std::string>("mpc_backend", "underact");
        config.mpcBackend = (mpcBackend == "underact" || mpcBackend == "underactuated") ? MpcBackendKind::UnderAct
            : MpcBackendKind::FullyAct;
        config.underact.mass = mass_;
        config.underact.controlDt = controlDt_;
        config.underact.maxThrust = node_->declare_parameter<double>("max_thrust", 92.0);
        config.underact.maxTorque = node_->declare_parameter<double>("max_torque", 10.0);
        config.underact.maxTilt = node_->declare_parameter<double>("attitude_max_tilt", 0.45);
        config.underact.maxAngularVelocity = node_->declare_parameter<double>("mpc_max_angular_velocity", 2.0);
        config.underact.maxWarmStartAge = node_->declare_parameter<double>("max_warm_start_age", 0.1);
        config.underact.warmStartTrajectory = node_->declare_parameter<bool>("warm_start_trajectory", true);
        config.underact.maxShiftStages = node_->declare_parameter<int>("max_shift_stages", 16);
        config.underact.maxConsecutiveFailures = node_->declare_parameter<int>("max_consecutive_solver_failures", 2);
        config.underact.coldStartQpAfterFailure = node_->declare_parameter<bool>("qp_cold_start_after_failure", true);
        warmUpEnabled_ = node_->declare_parameter<bool>("warmup_enabled", true);
        warmUpInterval_ = node_->declare_parameter<double>("warmup_interval", 0.05);
        warmUpMaxStateAge_ = node_->declare_parameter<double>("warmup_max_state_age", 0.1);
        RCLCPP_INFO(node_->get_logger(), "mpc_backend=%s", mpcBackend.c_str());
        config.minBaseHeight = node_->declare_parameter<double>("min_base_height", 0.3);
        config.hoverHomeEnabled = node_->declare_parameter<bool>("hover_home_enabled", false);
        config.hoverHome = Vec3d(
            node_->declare_parameter<double>("hover_home_x", 0.0),
            node_->declare_parameter<double>("hover_home_y", 0.0),
            node_->declare_parameter<double>("hover_home_z", 0.0));
        config.mpcRetryLimit = node_->declare_parameter<int>("mpc_retry_limit", 20);
        config.recoveryTimeout = node_->declare_parameter<double>("recovery_timeout", 3.0);
        config.graspOffset = misc::poseFromXyzRpy(
            Vec3d(
                node_->declare_parameter<double>("grasp_offset_x", 0.0),
                node_->declare_parameter<double>("grasp_offset_y", 0.0),
                node_->declare_parameter<double>("grasp_offset_z", 0.0)),
            node_->declare_parameter<double>("grasp_roll", 0.0),
            node_->declare_parameter<double>("__pi__tch", 0.0),
            node_->declare_parameter<double>("grasp_yaw", 0.0));
        config.preGraspOffset = node_->declare_parameter<double>("pre_grasp_offset", 0.12);
        config.alignPositionTolerance = node_->declare_parameter<double>("align_position_tolerance", 0.015);
        config.alignRotationTolerance = node_->declare_parameter<double>("align_rotation_tolerance", 0.035);
        config.approachPositionTolerance = node_->declare_parameter<double>("approach_position_tolerance", 0.06);
        config.approachRotationTolerance = node_->declare_parameter<double>("approach_rotation_tolerance", 0.2);
        config.alignVerticalTolerance = node_->declare_parameter<double>("align_vertical_tolerance", 0.02);
        config.approachVerticalTolerance = node_->declare_parameter<double>("approach_vertical_tolerance", 1.0);
        config.toolPositionTolerance = node_->declare_parameter<double>("tool_position_tolerance", 0.02);
        config.toolRotationTolerance = node_->declare_parameter<double>("tool_rotation_tolerance", 0.1);
        config.toolGoalSnapDistance = node_->declare_parameter<double>("tool_goal_snap_distance", 0.0);
        config.toolIntegralGain = node_->declare_parameter<double>("tool_integral_gain", 0.0);
        config.toolIntegralLimit = node_->declare_parameter<double>("tool_integral_limit", 0.0);
        config.toolIntegralAxisInTarget = declareVec3(
            "tool_integral_axis", Vec3d(0.0, 0.0, -1.0));
        if (taskType_ == "push_slider") {
            config.toolIntegralAxisInTarget = declareVec3(
                "push_slider_integral_axis", Vec3d(-1.0, 0.0, 0.0));
        }
        config.lockTargetYaw = node_->declare_parameter<bool>("lock_target_yaw", false);
        config.maxTargetAge = node_->declare_parameter<double>("max_target_age", 0.15);
        maxTargetAge_ = config.maxTargetAge;
        config.baseFilterTau = node_->declare_parameter<double>("base_filter_tau", 0.0);
        config.tracker.velocityGain = node_->declare_parameter<double>("tracker_velocity_gain", 0.3);
        config.tracker.measurementVelocityGain = node_->declare_parameter<double>("tracker_measurement_velocity_gain", 0.0);
        config.tracker.maxPredictionHorizon = node_->declare_parameter<double>("tracker_prediction_horizon", 0.1);
        config.tracker.maxLinearVelocity = node_->declare_parameter<double>("tracker_max_linear_velocity", 1.0);
        config.grasp.toolOffset = Vec3d(
            node_->declare_parameter<double>("tool_offset_x", 0.0110),
            node_->declare_parameter<double>("tool_offset_y", -0.0321),
            node_->declare_parameter<double>("tool_offset_z", -0.1855));
        config.jointSpeedScale = node_->declare_parameter<double>("joint_speed_scale", 1.0);
        config.latchTargetFollowRate = node_->declare_parameter<double>("latch_target_follow_rate", 0.1);
        config.taskTrajectory.referenceOmega = node_->declare_parameter<double>("task_reference_omega", 5.0);
        config.taskTrajectory.maxLinearSpeed = node_->declare_parameter<double>("task_max_linear_speed", 0.25);
        config.taskTrajectory.maxLinearAcceleration = node_->declare_parameter<double>("task_max_linear_acceleration", 0.5);
        config.taskTrajectory.maxAngularSpeed = node_->declare_parameter<double>("task_max_angular_speed", 0.5);
        config.taskTrajectory.baseReferenceOmega = node_->declare_parameter<double>("task_base_reference_omega", 3.0);
        config.taskTrajectory.maxBaseLinearSpeed = node_->declare_parameter<double>("task_base_max_linear_speed", 0.25);
        config.taskTrajectory.maxBaseLinearAcceleration = node_->declare_parameter<double>("task_base_max_linear_acceleration", 0.5);
        config.taskTrajectory.baseYawReferenceOmega = node_->declare_parameter<double>("task_base_yaw_reference_omega", 3.0);
        config.taskTrajectory.maxBaseYawSpeed = node_->declare_parameter<double>("task_base_max_yaw_speed", 0.5);
        config.taskTrajectory.maxBaseYawAcceleration = node_->declare_parameter<double>("task_base_max_yaw_acceleration", 1.0);
        config.underact.outputFilterGain = node_->declare_parameter<double>("output_filter_gain", 0.6);
        config.underact.actuationLatency = node_->declare_parameter<double>("mpc_actuation_latency", 0.0);
        const bool mapEnabled = node_->declare_parameter<bool>("map_enabled", false);
        GraspMapConfig mapConfig;
        mapConfig.cloudTopic = node_->declare_parameter<std::string>("map_cloud_topic", "");
        mapConfig.worldFrame = worldFrame_;
        mapConfig.updatePeriod = node_->declare_parameter<double>("map_update_period", 0.2);
        mapConfig.maxCloudAge = node_->declare_parameter<double>("map_max_cloud_age", 0.5);
        mapConfig.minRange = node_->declare_parameter<double>("map_min_range", 0.2);
        mapConfig.maxRange = node_->declare_parameter<double>("map_max_range", 4.0);
        mapConfig.minHeight = node_->declare_parameter<double>("map_min_height", -1.0);
        mapConfig.maxHeight = node_->declare_parameter<double>("map_max_height", 2.5);
        mapConfig.pointResolution = node_->declare_parameter<double>("map_point_resolution", 0.1);
        mapConfig.maxPoints = node_->declare_parameter<int>("map_max_points", 2500);
        config.obstacleAvoidanceEnabled = mapEnabled && !mapConfig.cloudTopic.empty();
        config.avoidanceClearance = node_->declare_parameter<double>("avoidance_clearance", 0.35);
        config.avoidanceBand = node_->declare_parameter<double>("avoidance_band", 1.5);
        config.avoidanceReplanMargin = node_->declare_parameter<double>("avoidance_replan_margin", 0.25);
        config.avoidanceBaseOffsetLimit = node_->declare_parameter<double>("avoidance_base_offset_limit", 0.3);
        config.avoidanceExclusionRadius = node_->declare_parameter<double>("avoidance_exclusion_radius", 0.35);
        loadArmDynamicsParams_();
        for (int i = 0; i < 4; ++ i) {
            armJointKp_[i] = node_->declare_parameter<double>(
                "arm_joint" + std::to_string(i + 1) + "_kp", armJointKp_[i]);
            armJointKd_[i] = node_->declare_parameter<double>(
                "arm_joint" + std::to_string(i + 1) + "_kd", armJointKd_[i]);
        }
        config.armDynamics = armDynamicsParams_;
        config.armJointKp = armJointKp_;
        config.armJointKd = armJointKd_;
        config.armReactionGain = node_->declare_parameter<double>("arm_reaction_gain", 1.0);
        config.armReactionCompensation = node_->declare_parameter<bool>("arm_reaction_enabled", true);
        controller_ = std::make_unique<GraspController>(config);
        if (!controller_->initialize()) {
            RCLCPP_ERROR(node_->get_logger(), "grasp MPC initialization failed; hover only");
        }
        if (config.obstacleAvoidanceEnabled) {
            try {
                obstacleMap_ = std::make_unique<GraspObstacleMap>(node_, mapConfig);
                controller_->setObstacleField(obstacleMap_.get());
                RCLCPP_INFO(node_->get_logger(), "obstacle map enabled topic=%s", mapConfig.cloudTopic.c_str());
            } catch (const std::exception& error) {
                RCLCPP_ERROR(node_->get_logger(), "obstacle map disabled: %s", error.what());
                controller_->setAvoidanceEnabled(false);
            }
        }

        AttitudeControllerParams attitudeParams;
        attitudeParams.maxTilt = config.underact.maxTilt;
        attitudeParams.maxThrust = config.underact.maxThrust;
        attitudeController_ = std::make_unique<AttitudeController>(attitudeParams);

        missionConfig_.preGrasp = preGrasp_;
        missionConfig_.targetStableDuration = node_->declare_parameter<double>("target_stable_duration", 0.3);
        missionConfig_.targetLostTimeout = node_->declare_parameter<double>("target_lost_timeout", 0.5);
        missionConfig_.approachTimeout = node_->declare_parameter<double>("approach_timeout", 10.0);
        missionConfig_.alignTimeout = node_->declare_parameter<double>("align_timeout", 5.0);
        missionConfig_.alignStableDuration = node_->declare_parameter<double>("align_stable_duration", 0.2);
        missionConfig_.closeTimeout = node_->declare_parameter<double>("close_timeout", 1.0);
        missionConfig_.liftDuration = node_->declare_parameter<double>("lift_duration", 1.0);
        missionConfig_.minLiftDuration = node_->declare_parameter<double>("min_lift_duration", 0.3);
        missionConfig_.liftHeight = node_->declare_parameter<double>("lift_height", 0.05);
        missionConfig_.verifyTimeout = node_->declare_parameter<double>("verify_timeout", 1.5);
        missionConfig_.placeDuration = node_->declare_parameter<double>("place_duration", 1.0);
        missionConfig_.retreatDuration = node_->declare_parameter<double>("retreat_duration", 1.0);
        missionConfig_.maxRetries = node_->declare_parameter<int>("max_retries", 3);
        missionConfig_.gripperOpen = node_->declare_parameter<double>("gripper_open", 1.0);
        missionConfig_.gripperClosed = node_->declare_parameter<double>("gripper_closed", 0.0);
        missionConfig_.gripperClosedPosition = node_->declare_parameter<double>("gripper_closed_position", 0.01);
        payloadMass_ = node_->declare_parameter<double>("payload_mass", 0.05);
        payloadCom_ = Vec3d(
            node_->declare_parameter<double>("payload_com_x", 0.0),
            node_->declare_parameter<double>("payload_com_y", 0.0),
            node_->declare_parameter<double>("payload_com_z", 0.0));
        wrenchParams_.enabled = node_->declare_parameter<bool>("wrench_est_enabled", false);
        wrenchParams_.mass = mass_;
        wrenchParams_.inertia = Vec3d(
            node_->declare_parameter<double>("wrench_est_inertia_x", 0.07511),
            node_->declare_parameter<double>("wrench_est_inertia_y", 0.09237),
            node_->declare_parameter<double>("wrench_est_inertia_z", 0.12653));
        wrenchParams_.velocityFilterTau = node_->declare_parameter<double>("wrench_est_velocity_filter_tau", 0.04);
        wrenchParams_.forceFilterTau = node_->declare_parameter<double>("wrench_est_force_filter_tau", 0.08);
        wrenchParams_.torqueFilterTau = node_->declare_parameter<double>("wrench_est_torque_filter_tau", 0.12);
        wrenchParams_.calibDuration = node_->declare_parameter<double>("wrench_est_calib_duration", 1.0);
        wrenchParams_.calibMaxLinearSpeed = node_->declare_parameter<double>("wrench_est_calib_max_linear_speed", 0.05);
        wrenchParams_.calibMaxAngularSpeed = node_->declare_parameter<double>("wrench_est_calib_max_angular_speed", 0.2);
        wrenchParams_.forceThreshold = node_->declare_parameter<double>("wrench_est_force_threshold", 0.3);
        wrenchParams_.torqueThreshold = node_->declare_parameter<double>("wrench_est_torque_threshold", 0.03);
        wrenchParams_.forceSteepness = node_->declare_parameter<double>("wrench_est_force_steepness", 2.0);
        wrenchParams_.torqueSteepness = node_->declare_parameter<double>("wrench_est_torque_steepness", 2.0);
        wrenchParams_.forceLimit = node_->declare_parameter<double>("wrench_est_force_limit", 10.0);
        wrenchParams_.torqueLimit = node_->declare_parameter<double>("wrench_est_torque_limit", 2.0);
        wrenchParams_.forceRateLimit = node_->declare_parameter<double>("wrench_est_force_rate_limit", 20.0);
        wrenchParams_.torqueRateLimit = node_->declare_parameter<double>("wrench_est_torque_rate_limit", 5.0);
        wrenchEstimator_.setParams(wrenchParams_);
        jointBias_ = config.jointBias;
        wrenchBackend_ = node_->declare_parameter<std::string>("wrench_est_backend", "analytic");
        actuatorWrenchEnabled_ = node_->declare_parameter<bool>("actuator_wrench_enabled", false);
        actuatorWrenchTopic_ = node_->declare_parameter<std::string>("actuator_wrench_topic", "actuator/wrench");
        actuatorWrenchTimeout_ = node_->declare_parameter<double>("actuator_wrench_timeout", 0.05);
#ifdef ARC_HAVE_WRENCH_MHE
        wrenchMheParams_.armDynamics = armDynamicsParams_;
        wrenchMheParams_.comOffset = config.comOffset;
        wrenchMheParams_.maxSolveTimeMs = node_->declare_parameter<double>("wrench_mhe_max_solve_time_ms", 20.0);
        wrenchMheParams_.maxConsecutiveFailures = node_->declare_parameter<int>("wrench_mhe_max_failures", 5);
        wrenchMheParams_.covarianceAdaptive = node_->declare_parameter<bool>("wrench_mhe_covariance_adaptive", true);
        wrenchMheParams_.initialForceVariance = node_->declare_parameter<double>(
            "wrench_mhe_initial_force_variance", wrenchMheParams_.initialForceVariance);
        wrenchMheParams_.initialTorqueVariance = node_->declare_parameter<double>(
            "wrench_mhe_initial_torque_variance", wrenchMheParams_.initialTorqueVariance);
        wrenchMheParams_.processForceStd = node_->declare_parameter<double>(
            "wrench_mhe_process_force_std", wrenchMheParams_.processForceStd);
        wrenchMheParams_.processTorqueStd = node_->declare_parameter<double>(
            "wrench_mhe_process_torque_std", wrenchMheParams_.processTorqueStd);
        wrenchMheParams_.measurementForceStd = node_->declare_parameter<double>(
            "wrench_mhe_measurement_force_std", wrenchMheParams_.measurementForceStd);
        wrenchMheParams_.measurementOmegaStd = node_->declare_parameter<double>(
            "wrench_mhe_measurement_omega_std", wrenchMheParams_.measurementOmegaStd);
        wrenchMheParams_.arrivalVarianceMin = node_->declare_parameter<double>(
            "wrench_mhe_arrival_variance_min", wrenchMheParams_.arrivalVarianceMin);
        wrenchMheParams_.arrivalVarianceMax = node_->declare_parameter<double>(
            "wrench_mhe_arrival_variance_max", wrenchMheParams_.arrivalVarianceMax);
        if (wrenchParams_.enabled && wrenchBackend_ == "mhe") {
            mheEstimator_ = std::make_unique<MheWrenchEstimator>(wrenchMheParams_);
            if (!mheEstimator_->initialize()) {
                RCLCPP_ERROR(node_->get_logger(), "wrench MHE solver unavailable, falling back to analytic estimator");
                mheEstimator_.reset();
            } else {
                RCLCPP_INFO(node_->get_logger(), "wrench MHE estimator enabled");
            }
        }
#else
        if (wrenchParams_.enabled && wrenchBackend_ == "mhe") {
            RCLCPP_WARN(node_->get_logger(), "wrench_est_backend=mhe but the MHE solver is not built, using analytic estimator");
            wrenchBackend_ = "analytic";
        }
#endif
        taskScript_ = std::make_unique<TaskScript>(makeSkills_());

        GraspVerifierConfig verifierConfig;
        verifierConfig.closedPosition = missionConfig_.gripperClosedPosition;
        verifierConfig.stableDuration = node_->declare_parameter<double>("verify_stable_duration", 0.2);
        verifierConfig.minEffort = node_->declare_parameter<double>("verify_min_effort", 0.0);
        verifierConfig.requireEffort = node_->declare_parameter<bool>("verify_require_effort", false);
        verifierConfig.minObjectRise = node_->declare_parameter<double>("verify_min_object_rise", 0.02);
        verifier_ = std::make_unique<GraspVerifier>(verifierConfig);

        SafetyConfig safetyConfig;
        safetyConfig.maxTilt = node_->declare_parameter<double>("max_tilt", 0.5);
        safetyConfig.odomTimeout = node_->declare_parameter<double>("odom_timeout", 0.05);
        safetyConfig.jointTimeout = node_->declare_parameter<double>("joint_timeout", 0.05);
        safetyConfig.maxTargetAge = maxTargetAge_;
        safetyConfig.maxSolveTimeMs = node_->declare_parameter<double>("max_solve_time_ms", 20.0);
        safetyConfig.solverHoldFailures = node_->declare_parameter<int>("solver_hold_failures", 2);
        safetyConfig.maxSolverFailures = node_->declare_parameter<int>("max_solver_failures", 5);
        safetyConfig.maxRecoveryEpisodes = node_->declare_parameter<int>("max_solver_recoveries", 3);
        safetyConfig.lioHoldTimeout = node_->declare_parameter<double>("lio_hold_timeout", 0.3);
        safetyConfig.lioAbortTimeout = node_->declare_parameter<double>("lio_abort_timeout", 5.0);
        safetyConfig.clearanceHoldThreshold = node_->declare_parameter<double>("safety_clearance_hold", 0.06);
        safetyMonitor_ = std::make_unique<SafetyMonitor>(safetyConfig, config.grasp);
    }
    void loadArmDynamicsParams_() {
        for (int i = 0; i < 4; ++ i) {
            const std::string prefix = "arm_link" + std::to_string(i + 1);
            ArmLinkParams& link = armDynamicsParams_.links[i];
            link.mass = node_->declare_parameter<double>(prefix + "_mass", link.mass);
            link.com = Vec3d(
                node_->declare_parameter<double>(prefix + "_com_x", link.com.x()),
                node_->declare_parameter<double>(prefix + "_com_y", link.com.y()),
                node_->declare_parameter<double>(prefix + "_com_z", link.com.z()));
            link.inertia = Vec3d(
                node_->declare_parameter<double>(prefix + "_inertia_x", link.inertia.x()),
                node_->declare_parameter<double>(prefix + "_inertia_y", link.inertia.y()),
                node_->declare_parameter<double>(prefix + "_inertia_z", link.inertia.z()));
            armDynamicsParams_.viscousFriction[i] = node_->declare_parameter<double>(
                "arm_joint" + std::to_string(i + 1) + "_viscous_friction",
                armDynamicsParams_.viscousFriction[i]);
            armDynamicsParams_.coulombFriction[i] = node_->declare_parameter<double>(
                "arm_joint" + std::to_string(i + 1) + "_coulomb_friction",
                armDynamicsParams_.coulombFriction[i]);
        }
        armDynamicsParams_.coulombEpsilon = node_->declare_parameter<double>(
            "arm_joint_coulomb_epsilon", armDynamicsParams_.coulombEpsilon);
        armDynamicsParams_.gravityWorld = Vec3d(
            node_->declare_parameter<double>("gravity_x", 0.0),
            node_->declare_parameter<double>("gravity_y", 0.0),
            node_->declare_parameter<double>("gravity_z", -9.81));
    }
    void initRos_() {
        const size_t odomQueueDepth = toolMode_ ? 2 : 20;
        const size_t jointQueueDepth = toolMode_ ? 2 : 50;
        odomSub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "odom_world", odomQueueDepth,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom_(msg); });
        jointSub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", jointQueueDepth,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) { onJoint_(msg); });
        targetSub_ = node_->create_subscription<arcmsgs::msg::TargetPose>(
            "perception/object_pose", 10,
            [this](const arcmsgs::msg::TargetPose::SharedPtr msg) { onTarget_(msg); });
        commandSub_ = node_->create_subscription<arcmsgs::msg::GraspCommand>(
            "grasp/command", 10,
            [this](const arcmsgs::msg::GraspCommand::SharedPtr msg) { onCommand_(msg); });
        estopSub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "safety/estop", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) { emergencyStop_ = msg->data; });
        if (actuatorWrenchEnabled_) {
            actuatorWrenchSub_ = node_->create_subscription<arcmsgs::msg::ActuatorWrench>(
                actuatorWrenchTopic_, 10,
                [this](const arcmsgs::msg::ActuatorWrench::SharedPtr msg) { onActuatorWrench_(msg); });
        }
        if (!taskType_.empty() && taskType_ != "grasp" && !taskStatusTopic_.empty()) {
            taskStatusSub_ = node_->create_subscription<arcmsgs::msg::TaskStatus>(
                taskStatusTopic_, 10,
                [this](const arcmsgs::msg::TaskStatus::SharedPtr msg) { onTaskStatus_(msg); });
        }
        if (!lioStatusTopic_.empty()) {
            lioStatusSub_ = node_->create_subscription<arcmsgs::msg::LioStatus>(
                lioStatusTopic_, 10,
                [this](const arcmsgs::msg::LioStatus::SharedPtr msg) {
                    onLioStatus_(msg);
                });
            lioStatusEnabled_ = true;
        }

        uamCommandPub_ = node_->create_publisher<arcmsgs::msg::UamCommand>("control/uam_cmd", 10);
        attitudeCommandPub_ = node_->create_publisher<arcmsgs::msg::AttitudeCommand>("control/attitude_cmd", 10);
        statePub_ = node_->create_publisher<arcmsgs::msg::GraspState>("grasp/state", 10);
        eePosePub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("grasp/ee_pose", 10);
        wrenchEstPub_ = node_->create_publisher<arcmsgs::msg::WrenchEstimate>("grasp/wrench", 10);

        if (toolMode_) {
            const double pollRate = std::max(controlRate_, 200.0);
            controlTimer_ = node_->create_wall_timer(
                std::chrono::duration<double>(1.0 / pollRate), [this]() { tryControlNow_(); });
        } else {
            controlTimer_ = node_->create_wall_timer(
                std::chrono::duration<double>(controlDt_), [this]() { controlTimerCallback_(); });
        }
    }
    void onTaskStatus_(const arcmsgs::msg::TaskStatus::SharedPtr msg) {
        if (msg->success && msg->task == taskType_) {
            taskSuccessLatched_ = true;
        }
    }
    void onActuatorWrench_(const arcmsgs::msg::ActuatorWrench::SharedPtr msg) {
        const double fallback = node_->now().seconds();
        const double stamp = msg->header.stamp.sec > 0 || msg->header.stamp.nanosec > 0
            ? rclcpp::Time(msg->header.stamp).seconds() : fallback;
        ActuatorWrenchSample sample;
        sample.forceWorld = Vec3d(
            msg->force_world.x, msg->force_world.y, msg->force_world.z);
        sample.torqueBody = Vec3d(
            msg->torque_body.x, msg->torque_body.y, msg->torque_body.z);
        sample.stamp = stamp;
        sample.valid = sample.forceWorld.allFinite() && sample.torqueBody.allFinite();
        actuatorWrenchSource_.update(sample);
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
        state_.stamp = rclcpp::Time(msg->header.stamp).seconds();
        lastOdomStamp_ = state_.stamp > 0.0 ? state_.stamp : node_->now().seconds();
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
        jointStamp_ = rclcpp::Time(msg->header.stamp).seconds();
        for (size_t i = 0; i < jointNames_.size() && i < 4; ++ i) {
            const auto it = std::find(msg->name.begin(), msg->name.end(), jointNames_[i]);
            if (it == msg->name.end()) {
                continue;
            }
            const size_t index = static_cast<size_t>(std::distance(msg->name.begin(), it));
            if (index < msg->position.size() && std::isfinite(msg->position[index])) {
                state_.jointPosition[static_cast<int>(i)] = msg->position[index];
            }
            if (index < msg->velocity.size() && std::isfinite(msg->velocity[index])) {
                state_.jointVelocity[static_cast<int>(i)] = msg->velocity[index];
            }
        }

        const auto left = std::find(msg->name.begin(), msg->name.end(), "arm_lfinger_joint");
        const auto right = std::find(msg->name.begin(), msg->name.end(), "arm_rfinger_joint");
        double gripperSum = 0.0;
        double effortSum = 0.0;
        int gripperCount = 0;
        if (left != msg->name.end()) {
            const size_t index = static_cast<size_t>(std::distance(msg->name.begin(), left));
            if (index < msg->position.size() && std::isfinite(msg->position[index])) {
                gripperSum += msg->position[index]; ++ gripperCount;
            }
            if (index < msg->effort.size() && std::isfinite(msg->effort[index])) {
                effortSum += msg->effort[index];
            }
        }
        if (right != msg->name.end()) {
            const size_t index = static_cast<size_t>(std::distance(msg->name.begin(), right));
            if (index < msg->position.size() && std::isfinite(msg->position[index])) {
                gripperSum += msg->position[index]; ++ gripperCount;
            }
            if (index < msg->effort.size() && std::isfinite(msg->effort[index])) {
                effortSum += msg->effort[index];
            }
        }
        if (gripperCount > 0) {
            state_.gripper = gripperSum / static_cast<double>(gripperCount);
            gripperEffort_ = effortSum / static_cast<double>(gripperCount);
        }
        lastJointStamp_ = node_->now().seconds();
        hasJoint_ = true;
    }
    void tryControlNow_() {
        if (!hasOdom_ || !hasJoint_) {
            return;
        }
        const double now = node_->now().seconds();
        if (now > state_.stamp && now - state_.stamp > maxControlStateAge_) {
            return;
        }
        if (now > jointStamp_ && now - jointStamp_ > maxControlStateAge_) {
            return;
        }
        if (std::abs(state_.stamp - jointStamp_) > 0.03) {
            return;
        }
        if (lastControlStamp_ > 0.0 && state_.stamp <= lastControlStamp_ + 1e-6) {
            return;
        }
        controlTimerCallback_();
    }
    void onTarget_(const arcmsgs::msg::TargetPose::SharedPtr msg) {
        const double now = node_->now().seconds();
        const std::string& frameId = msg->header.frame_id;
        const bool isBaseFrame = frameId == baseFrame_;
        const bool isWorldFrame = frameId == worldFrame_;
        if (!isBaseFrame && !isWorldFrame) { ++ frameMismatchCount_;
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "reject target frame=%s expected=%s/%s total=%d",
                frameId.c_str(), baseFrame_.c_str(), worldFrame_.c_str(),
                frameMismatchCount_);
            targetReceived_ = false;
            return;
        }
        if (!hasOdom_) {
            targetReceived_ = false;
            return;
        }
        const double stamp = msg->header.stamp.sec > 0 || msg->header.stamp.nanosec > 0 ? rclcpp::Time(msg->header.stamp).seconds() : now;
        GraspTarget target;
        target.stamp = stamp;
        target.targetId = msg->target_id;
        target.pose = misc::poseFromXyzQuaternion(
            Vec3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z),
            Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z).normalized());
        target.linearVelocity = Vec3d(msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z);
        target.angularVelocity = Vec3d(msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z);
        target.age = std::max(msg->age_s, now - stamp);

        bool valid = msg->valid;
        double targetWorldZ = target.pose.translation().z();
        if (isBaseFrame) {
            const Mat3d rotation = state_.orientation.toRotationMatrix();
            targetWorldZ = (state_.position + rotation * target.pose.translation()).z();
        }
        const bool aboveMinZ = targetWorldZ >= minTargetZ_;
        valid = valid && aboveMinZ;
        if (msg->valid && aboveMinZ) {
            targetWasHigh_ = true;
        } else if (msg->valid && targetWasHigh_ && !aboveMinZ) {
            targetWasHigh_ = false;
            if (taskScript_ != nullptr) {
                const GraspState missionState = taskScript_->state();
                if (missionState != GraspState::IDLE && missionState != GraspState::DONE && missionState != GraspState::ABORT) {
                    taskScript_->abort(now, GraspResult::FATAL, "object dropped");
                }
            }
        }
        target.valid = valid;

        lastTarget_ = target;
        lastTargetStamp_ = now;
        if (isBaseFrame) {
            const Mat3d rotation = state_.orientation.toRotationMatrix();
            lastTargetWorld_ = target;
            lastTargetWorld_.pose.translation() = state_.position + rotation * target.pose.translation();
            lastTargetWorld_.pose.linear() = rotation * target.pose.linear();
        } else {
            lastTargetWorld_ = target;
        }
        if (msg->valid) {
            lastTargetYaw_ = misc::rpyFromQuaternion(Eigen::Quaterniond(target.pose.linear()))[2];
        }
        targetReceived_ = target.valid;

        if (controller_ != nullptr) {
            if (isBaseFrame) {
                controller_->setTargetBase(target);
            } else {
                controller_->setTarget(target, now);
            }
        }
    }
    void onCommand_(const arcmsgs::msg::GraspCommand::SharedPtr msg) {
        const double now = node_->now().seconds();
        switch (msg->command) {
            case arcmsgs::msg::GraspCommand::COMMAND_START: {
                targetWasHigh_ = false;
                taskSuccessLatched_ = false;
                taskScript_->start(msg->target_id, now);
                if (verifier_ != nullptr) {
                    verifier_->reset();
                }
                if (safetyMonitor_ != nullptr) {
                    safetyMonitor_->reset();
                }
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_RETRY: {
                taskSuccessLatched_ = false;
                taskScript_->retry(now);
                if (verifier_ != nullptr) {
                    verifier_->reset();
                }
                if (safetyMonitor_ != nullptr) {
                    safetyMonitor_->reset();
                }
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_ABORT: {
                taskSuccessLatched_ = false;
                taskScript_->abort(now, GraspResult::RETRYABLE, "operator abort");
                wrenchEstimator_.reset();
                actuatorWrenchSource_.reset();
#ifdef ARC_HAVE_WRENCH_MHE
                if (mheEstimator_) {
                    mheEstimator_->reset();
                }
#endif
                hasLastUamCommand_ = false;
                if (verifier_ != nullptr) {
                    verifier_->reset();
                }
                if (controller_ != nullptr) {
                    controller_->reset();
                    controller_->clearPayload();
                }
                if (safetyMonitor_ != nullptr) {
                    safetyMonitor_->reset();
                }
                payloadActive_ = false;
                break;
            }
            case arcmsgs::msg::GraspCommand::COMMAND_HOME: {
                taskSuccessLatched_ = false;
                taskScript_->reset(now);
                wrenchEstimator_.reset();
                actuatorWrenchSource_.reset();
#ifdef ARC_HAVE_WRENCH_MHE
                if (mheEstimator_) {
                    mheEstimator_->reset();
                }
#endif
                hasLastUamCommand_ = false;
                if (verifier_ != nullptr) {
                    verifier_->reset();
                }
                if (controller_ != nullptr) {
                    controller_->reset();
                    controller_->clearPayload();
                }
                if (safetyMonitor_ != nullptr) {
                    safetyMonitor_->reset();
                }
                payloadActive_ = false;
                break;
            }
            default: {
                break;
            }
        }
    }
    void controlTimerCallback_() {
        if (!hasOdom_ || !hasJoint_) {
            return;
        }
        if (toolMode_ && std::abs(state_.stamp - jointStamp_) > 0.03) {
            return;
        }

        const double now = node_->now().seconds();
        const double stateStamp = state_.stamp;
        if (stateStamp > 1e-6) {
            if (lastControlStamp_ > 0.0 && stateStamp <= lastControlStamp_ + 1e-6) {
                return;
            }
            if (lastControlStamp_ > 0.0) {
                const double period = stateStamp - lastControlStamp_;
                if (period > 1e-4) {
                    measuredDt_ = std::clamp(period, 0.001, 0.1);
                }
            }
            lastControlStamp_ = stateStamp;
        }
        const double measuredDt = measuredDt_;

        if (obstacleMap_) {
            obstacleMap_->update(state_.position, state_.orientation);
        }

        const bool targetValid = targetReceived_ && lastTarget_.valid && (now - lastTargetStamp_) <= targetTimeout_;

        bool objectSecured = false;
        if (verifier_ != nullptr && controller_ != nullptr) {
            GraspVerifierInput verifierInput;
            verifierInput.now = now;
            verifierInput.targetValid = targetValid;
            verifierInput.targetPose = lastTargetWorld_.pose;
            verifierInput.gripperPosition = state_.gripper;
            verifierInput.gripperEffort = gripperEffort_;
            objectSecured = verifier_->update(verifierInput);
        }

        const bool payloadPhase = taskScript_->state() == GraspState::LIFT || taskScript_->state() == GraspState::VERIFY
            || taskScript_->state() == GraspState::PLACE;
        if (controller_ != nullptr) {
            if (objectSecured && payloadPhase && !payloadActive_) {
                controller_->setPayload(payloadMass_, payloadCom_);
                payloadActive_ = true;
                wrenchParams_.mass = mass_ + payloadMass_;
                wrenchEstimator_.setParams(wrenchParams_);
            } else if ((!objectSecured || !payloadPhase) && payloadActive_) {
                controller_->clearPayload();
                payloadActive_ = false;
                wrenchParams_.mass = mass_;
                wrenchEstimator_.setParams(wrenchParams_);
            }
        }

        if (controller_ != nullptr && taskScript_ != nullptr && wrenchEstimator_.params().enabled) {
            const GraspState missionState = taskScript_->state();
            const bool allowCalibration = missionState == GraspState::IDLE
                || missionState == GraspState::SEARCH;
            UamCommand estimatorCommand = hasLastUamCommand_ ? lastUamCommand_ : UamCommand();
            if (actuatorWrenchEnabled_ && actuatorWrenchSource_.fresh(now, actuatorWrenchTimeout_)) {
                const ActuatorWrenchSample actuator = actuatorWrenchSource_.sample();
                estimatorCommand.force = actuator.forceWorld;
                estimatorCommand.torque = actuator.torqueBody;
            }
            const WrenchEstimate estimate = wrenchEstimator_.update(state_, estimatorCommand, measuredDt, allowCalibration);
            const int wrenchState = wrenchEstimator_.running() ? 2 : (wrenchEstimator_.calibrating() ? 1 : 0);
            if (wrenchState != lastWrenchState_) {
                const char* stateName = wrenchState == 2 ? "running" : (wrenchState == 1 ? "calibrating" : "stopped");
                RCLCPP_INFO(node_->get_logger(), "wrench estimator %s", stateName);
                lastWrenchState_ = wrenchState;
            }
            WrenchEstimate applied = estimate;
            uint8_t appliedBackend = 0;
            double appliedSolveTimeMs = 0.0;
#ifdef ARC_HAVE_WRENCH_MHE
            if (mheEstimator_ && mheEstimator_->initialized() && wrenchBackend_ == "mhe") {
                WrenchMeasurement measurement;
                measurement.forceWorld = wrenchEstimator_.rawForce();
                measurement.angularVelocity = state_.angularVelocity;
                measurement.jointPosition = state_.jointPosition;
                measurement.jointVelocity = state_.jointVelocity;
                measurement.stamp = now;
                measurement.valid = hasOdom_ && hasJoint_ && wrenchEstimator_.rawValid();
                Vec4d jointTorque = Vec4d::Zero();
                Vec3d actuatorTorque = Vec3d::Zero();
                if (hasLastUamCommand_) {
                    actuatorTorque = estimatorCommand.torque;
                    for (int i = 0; i < 4; ++ i) {
                        jointTorque[i] = armJointKp_[i] * (lastUamCommand_.joint[i] - state_.jointPosition[i] - jointBias_[i])
                            - armJointKd_[i] * state_.jointVelocity[i];
                    }
                }
                const Vec3d gravityBase = state_.orientation.conjugate() * armDynamicsParams_.gravityWorld;
                const WrenchEstimate mheEstimate = mheEstimator_->update(
                    measurement, actuatorTorque, jointTorque, gravityBase, measuredDt, allowCalibration);
                if (mheEstimate.valid && mheEstimator_->healthy()) {
                    applied = mheEstimate;
                    appliedBackend = 1;
                    appliedSolveTimeMs = mheEstimator_->solveTimeMs();
                }
                const int mheState = mheEstimator_->healthy() ? (mheEstimate.valid ? 2 : 1) : 0;
                if (mheState != lastMheState_) {
                    const char* stateName = mheState == 2 ? "running" : (mheState == 1 ? "starting" : "failed");
                    RCLCPP_INFO(node_->get_logger(), "wrench MHE %s", stateName);
                    lastMheState_ = mheState;
                }
            }
#endif
            controller_->setDisturbanceEstimate(applied);
            lastAppliedWrench_ = applied;
            lastAppliedWrenchBackend_ = appliedBackend;
            lastAppliedWrenchSolveMs_ = appliedSolveTimeMs;
            hasLastAppliedWrench_ = true;
        }

        const SkillInput skillInput = makeSkillInput_(now, targetValid, objectSecured);
        SafetyInput safetyInput;
        safetyInput.now = now;
        safetyInput.odomStamp = lastOdomStamp_;
        safetyInput.jointStamp = lastJointStamp_;
        safetyInput.hasState = hasOdom_ && hasJoint_;
        safetyInput.targetValid = targetReceived_ && lastTarget_.valid;
        safetyInput.targetAge = lastTarget_.stamp > 0.0 ? now - lastTarget_.stamp : 1e6;
        safetyInput.solverStatus = controller_ != nullptr && controller_->initialized() ? controller_->solverStatus() : 0;
        safetyInput.solveTimeMs = controller_ != nullptr && controller_->initialized() ? controller_->solveTimeMs() : 0.0;
        safetyInput.state = state_;
        safetyInput.emergencyStop = emergencyStop_;
        safetyInput.clearanceValid = controller_ != nullptr && controller_->clearanceValid();
        safetyInput.clearance = controller_ != nullptr ? controller_->minClearance() : 1e6;
        safetyInput.lioHealthEnabled = lioStatusEnabled_;
        if (lioStatusEnabled_) {
            const double statusAge = lastLioStatusReceipt_ < 0.0 ? 1e6 : now - lastLioStatusReceipt_;
            const bool lioDegraded = statusAge > 0.5 || lioStatusDegraded_ || !lioStatusValid_;
            if (lioDegraded) {
                if (lioDegradedSince_ < 0.0) {
                    lioDegradedSince_ = now;
                }
                safetyInput.lioDegraded = true;
                safetyInput.lioDegradedFor = now - lioDegradedSince_;
                safetyInput.lioReason = statusAge > 0.5 ? "lio status timeout" : lioStatusReason_;
            } else {
                lioDegradedSince_ = -1.0;
            }
        }
        const SafetyOutput safety = safetyMonitor_->tick(safetyInput);
        if (safety.action != SafetyAction::OK) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 1000,
                "safety action=%d reason=%s", static_cast<int>(safety.action),
                safety.reason.c_str());
        }

        UamCommand command;
        SkillOutput output;
        if (safety.action == SafetyAction::ABORT || safety.action == SafetyAction::LAND) {
            taskScript_->abort(now, GraspResult::FATAL, safety.reason);
            output.state = GraspState::ABORT;
            output.result = GraspResult::FATAL;
            output.targetId = taskScript_->targetId();
            output.detail = safety.reason;
            output.gripper = missionConfig_.gripperOpen;
            output.active = false;
            command = hoverCommand_();
            command.gripper = output.gripper;
        } else if (safety.action == SafetyAction::RECOVER) {
            output.state = GraspState::RECOVER;
            output.result = GraspResult::RETRYABLE;
            output.targetId = taskScript_->targetId();
            output.detail = safety.reason;
            const bool holdingObject = taskScript_->state() == GraspState::CLOSE || taskScript_->state() == GraspState::LIFT
                || taskScript_->state() == GraspState::VERIFY || taskScript_->state() == GraspState::PLACE;
            output.gripper = holdingObject ? missionConfig_.gripperClosed : missionConfig_.gripperOpen;
            output.active = false;
            command = hoverCommand_();
            command.gripper = output.gripper;
            if (warmUpEnabled_ && controller_ != nullptr && controller_->initialized() && now - lastOdomStamp_ <= warmUpMaxStateAge_
                && now - lastJointStamp_ <= warmUpMaxStateAge_) {
                controller_->warmUp(state_, measuredDt);
                lastWarmUpTime_ = now;
            }
        } else if (safety.action == SafetyAction::HOLD) {
            output.state = taskScript_->state();
            output.result = GraspResult::RETRYABLE;
            output.targetId = taskScript_->targetId();
            output.detail = safety.reason;
            const bool holdingObject = output.state == GraspState::CLOSE || output.state == GraspState::LIFT
                || output.state == GraspState::VERIFY || output.state == GraspState::PLACE;
            output.gripper = holdingObject ? missionConfig_.gripperClosed : missionConfig_.gripperOpen;
            output.active = false;
            command = hoverCommand_();
            command.gripper = output.gripper;
        } else {
            output = taskScript_->tick(skillInput);
            if (output.state == GraspState::LIFT && lastMissionState_ != GraspState::LIFT && verifier_ != nullptr) {
                verifier_->reset();
            }
            lastMissionState_ = output.state;
            bool solved = false;
            if (output.active && targetValid && controller_ != nullptr && controller_->initialized()) {
                solved = controller_->update(state_, now, measuredDt, output.gripper, output.preGrasp, output.eeOffset, output.state, command, output.goalMode);
            } else if (output.state == GraspState::DONE && controller_ != nullptr && doneMpcHold_) {
                solved = controller_->hold(state_, measuredDt, output.gripper, command);
            }
            if (!solved) {
                command = hoverCommand_();
                command.gripper = output.gripper;
            }
        }

        const bool warmUpState = output.state == GraspState::IDLE || output.state == GraspState::SEARCH;
        if (warmUpEnabled_ && warmUpState && !output.active && controller_ != nullptr && controller_->initialized()
            && now - lastOdomStamp_ <= warmUpMaxStateAge_ && now - lastJointStamp_ <= warmUpMaxStateAge_
            && now - lastWarmUpTime_ >= warmUpInterval_) {
            controller_->warmUp(state_, measuredDt);
            lastWarmUpTime_ = now;
        }

        publishEndEffector_();
        double commandYaw = lastTargetYaw_;
        if (output.active) {
            hasHoverYaw_ = true;
            hoverYaw_ = lastTargetYaw_;
        } else if (!hasHoverYaw_) {
            hoverYaw_ = 0.0;
            hasHoverYaw_ = true;
        }
        commandYaw = hoverYaw_;
        publishCommand_(command, commandYaw);
        lastUamCommand_ = command;
        hasLastUamCommand_ = true;
        publishState_(output);
    }
    std::vector<std::unique_ptr<Skill>> makeSkills_() {
        std::vector<std::unique_ptr<Skill>> skills;
        if (taskType_.empty() || taskType_ == "grasp") {
            skills.push_back(std::make_unique<GraspSkill>(missionConfig_));
        } else if (taskType_ == "press_button") {
            ReachSkillParams reach;
            reach.approachDistance = toolReachOffset_;
            reach.stableDuration = toolReachStableDuration_;
            reach.timeout = toolReachTimeout_;
            reach.targetLostTimeout = toolTargetLostTimeout_;
            reach.gripper = missionConfig_.gripperOpen;
            skills.push_back(std::make_unique<ReachSkill>(reach));
            ContactSkillParams contact;
            contact.startOffset = -toolReachOffset_;
            contact.endOffset = toolContactDepth_;
            contact.engageDuration = toolContactDuration_;
            contact.stableDuration = toolContactStableDuration_;
            contact.holdDuration = toolContactHoldDuration_;
            contact.timeout = toolContactTimeout_;
            contact.targetLostTimeout = toolTargetLostTimeout_;
            contact.alongTolerance = toolContactAlongTolerance_;
            contact.lateralTolerance = toolContactLateralTolerance_;
            contact.rotationTolerance = toolContactRotationTolerance_;
            contact.completeOnTaskSuccess = toolContactUseTaskSuccess_;
            contact.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ContactSkill>(contact));
            RetreatSkillParams retreat;
            retreat.startOffset = toolContactDepth_;
            retreat.endOffset = -toolRetreatDistance_;
            retreat.duration = toolRetreatDuration_;
            retreat.gripper = missionConfig_.gripperOpen;
            skills.push_back(std::make_unique<RetreatSkill>(retreat));
        } else if (taskType_ == "pull_lever") {
            ReachSkillParams reach;
            reach.approachDistance = toolReachOffset_;
            reach.endOffsetInTarget = pullLeverStartOffset_;
            reach.stableDuration = toolReachStableDuration_;
            reach.timeout = toolReachTimeout_;
            reach.targetLostTimeout = toolTargetLostTimeout_;
            reach.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ReachSkill>(reach));
            ContactSkillParams insert;
            insert.useLocalOffsets = true;
            insert.startLocalOffset = pullLeverStartOffset_ + Vec3d(0.0, 0.0, toolReachOffset_);
            insert.endLocalOffset = pullLeverStartOffset_;
            insert.engageDuration = toolContactDuration_;
            insert.stableDuration = toolContactStableDuration_;
            insert.holdDuration = toolContactHoldDuration_;
            insert.timeout = toolContactTimeout_;
            insert.targetLostTimeout = toolTargetLostTimeout_;
            insert.alongTolerance = toolContactAlongTolerance_;
            insert.lateralTolerance = toolContactLateralTolerance_;
            insert.rotationTolerance = toolContactRotationTolerance_;
            insert.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ContactSkill>(insert));
            ContactSkillParams contact;
            contact.useLocalOffsets = true;
            contact.startLocalOffset = pullLeverStartOffset_;
            const Vec3d pullDirection = pullLeverDirection_.norm() > 1e-6
                ? Vec3d(pullLeverDirection_.normalized()) : Vec3d(0.0, -1.0, -0.4).normalized();
            contact.endLocalOffset = pullLeverStartOffset_ + pullLeverDistance_ * pullDirection;
            contact.engageDuration = pullLeverDuration_;
            contact.stableDuration = toolContactStableDuration_;
            contact.holdDuration = toolContactHoldDuration_;
            contact.timeout = pullLeverTimeout_;
            contact.targetLostTimeout = toolTargetLostTimeout_;
            contact.completeOnTaskSuccess = toolContactUseTaskSuccess_;
            contact.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ContactSkill>(contact));
            RetreatSkillParams retreat;
            retreat.useLocalOffsets = true;
            retreat.startLocalOffset = contact.endLocalOffset;
            retreat.endLocalOffset = contact.endLocalOffset + Vec3d(0.0, 0.0, toolRetreatDistance_);
            retreat.duration = toolRetreatDuration_;
            retreat.gripper = missionConfig_.gripperOpen;
            skills.push_back(std::make_unique<RetreatSkill>(retreat));
        } else if (taskType_ == "push_slider") {
            ReachSkillParams reach;
            reach.approachDistance = toolReachOffset_;
            reach.endOffsetInTarget = pushSliderStartOffset_;
            reach.stableDuration = toolReachStableDuration_;
            reach.timeout = toolReachTimeout_;
            reach.targetLostTimeout = toolTargetLostTimeout_;
            reach.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ReachSkill>(reach));
            ContactSkillParams insert;
            insert.useLocalOffsets = true;
            insert.startLocalOffset = pushSliderStartOffset_ + Vec3d(0.0, 0.0, toolReachOffset_);
            insert.endLocalOffset = pushSliderStartOffset_;
            insert.engageDuration = toolContactDuration_;
            insert.stableDuration = toolContactStableDuration_;
            insert.holdDuration = toolContactHoldDuration_;
            insert.timeout = toolContactTimeout_;
            insert.targetLostTimeout = toolTargetLostTimeout_;
            insert.alongTolerance = toolContactAlongTolerance_;
            insert.lateralTolerance = toolContactLateralTolerance_;
            insert.rotationTolerance = toolContactRotationTolerance_;
            insert.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ContactSkill>(insert));
            ContactSkillParams contact;
            contact.useLocalOffsets = true;
            contact.startLocalOffset = pushSliderStartOffset_;
            const Vec3d pushDirection = pushSliderDirection_.norm() > 1e-6
                ? Vec3d(pushSliderDirection_.normalized()) : Vec3d(-1.0, 0.0, 0.0);
            contact.endLocalOffset = pushSliderStartOffset_ + pushSliderDistance_ * pushDirection;
            contact.engageDuration = pushSliderDuration_;
            contact.stableDuration = toolContactStableDuration_;
            contact.holdDuration = toolContactHoldDuration_;
            contact.timeout = pushSliderTimeout_;
            contact.targetLostTimeout = toolTargetLostTimeout_;
            contact.completeOnTaskSuccess = toolContactUseTaskSuccess_;
            contact.gripper = missionConfig_.gripperClosed;
            skills.push_back(std::make_unique<ContactSkill>(contact));
            RetreatSkillParams retreat;
            retreat.useLocalOffsets = true;
            retreat.startLocalOffset = contact.endLocalOffset;
            retreat.endLocalOffset = contact.endLocalOffset + Vec3d(0.0, 0.0, toolRetreatDistance_);
            retreat.duration = toolRetreatDuration_;
            retreat.gripper = missionConfig_.gripperOpen;
            skills.push_back(std::make_unique<RetreatSkill>(retreat));
        } else {
            RCLCPP_WARN(node_->get_logger(), "unknown task_type=%s, falling back to grasp", taskType_.c_str());
            skills.push_back(std::make_unique<GraspSkill>(missionConfig_));
        }
        return skills;
    }
    SkillInput makeSkillInput_(double now, bool targetValid, bool objectSecured) const {
        SkillInput input;
        input.now = now;
        input.targetValid = targetValid;
        input.targetAge = targetValid ? now - lastTarget_.stamp : 1e6;
        input.objectSecured = objectSecured;
        input.taskSuccess = taskSuccessLatched_;
        input.mpcFault = controller_ == nullptr || !controller_->initialized();
        if (lastTargetWorld_.pose.matrix().allFinite()) {
            input.targetPosition = lastTargetWorld_.pose.translation();
            const Eigen::Quaterniond orientation(lastTargetWorld_.pose.linear());
            if (orientation.coeffs().allFinite() && orientation.squaredNorm() > 1e-6) {
                input.targetOrientation = orientation.normalized();
            }
        }
        if (controller_ != nullptr) {
            const EeState tool = controller_->kinematics().forwardKinematics(state_, true);
            input.toolPosition = tool.position;
            input.toolOrientation = tool.orientation;
        }
        if (targetValid && controller_ != nullptr && controller_->initialized()) {
            const SkillOutput& lastOutput = taskScript_->lastOutput();
            if (lastOutput.goalMode == GoalMode::Tool) {
                input.aligned = controller_->converged(state_, lastTarget_, false, GoalMode::Tool, lastOutput.eeOffset);
            } else {
                const bool approachPhase = taskScript_->state() == GraspState::APPROACH_VISUAL;
                input.aligned = controller_->converged(state_, lastTarget_, approachPhase);
            }
        }
        return input;
    }
    UamCommand hoverCommand_() {
        if (controller_ != nullptr) {
            UamCommand command = controller_->hoverCommand(state_, measuredDt_);
            command.gripper = state_.gripper;
            return command;
        }
        UamCommand command;
        command.force = Vec3d(0.0, 0.0, mass_ * 9.81 * hoverThrustScale_);
        command.torque.setZero();
        command.joint = state_.jointPosition;
        command.gripper = state_.gripper;
        command.mode = 0;
        command.backend = MpcBackendKind::FullyAct;
        return command;
    }
    void publishEndEffector_() {
        if (controller_ == nullptr) {
            return;
        }
        const EeState ee = controller_->kinematics().forwardKinematics(state_, false);
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = node_->now();
        pose.header.frame_id = worldFrame_;
        pose.pose.position.x = ee.position.x();
        pose.pose.position.y = ee.position.y();
        pose.pose.position.z = ee.position.z();
        pose.pose.orientation.w = ee.orientation.w();
        pose.pose.orientation.x = ee.orientation.x();
        pose.pose.orientation.y = ee.orientation.y();
        pose.pose.orientation.z = ee.orientation.z();
        eePosePub_->publish(pose);
    }
    void publishCommand_(const UamCommand& command, double yaw) {
        arcmsgs::msg::UamCommand message;
        message.header.stamp = node_->now();
        message.header.frame_id = worldFrame_;
        if (latencyTrace_ && (++ latencyCommandCount_ % 10 == 0)) {
            const auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            std::fprintf(stderr, "LAT CMD_CTRL t=%.9f stamp=%.9f\n", nowNs * 1e-9, rclcpp::Time(message.header.stamp).seconds());
        }
        message.force.x = command.force.x();
        message.force.y = command.force.y();
        message.force.z = command.force.z();
        message.torque.x = command.torque.x();
        message.torque.y = command.torque.y();
        message.torque.z = command.torque.z();
        for (int i = 0; i < 4; ++ i) {
            message.arm_joint[i] = command.joint[i];
        }
        message.gripper = command.gripper;
        message.mode = command.mode;
        uamCommandPub_->publish(message);

        if (command.backend == MpcBackendKind::UnderAct) {
            arcmsgs::msg::AttitudeCommand attitude;
            attitude.header = message.header;
            attitude.orientation.w = command.orientation.w();
            attitude.orientation.x = command.orientation.x();
            attitude.orientation.y = command.orientation.y();
            attitude.orientation.z = command.orientation.z();
            attitude.thrust = command.thrust;
            attitude.torque.x = command.torque.x();
            attitude.torque.y = command.torque.y();
            attitude.torque.z = command.torque.z();
            for (int i = 0; i < 4; ++ i) {
                attitude.arm_joint[i] = command.joint[i];
            }
            attitude.gripper = command.gripper;
            attitude.mode = arcmsgs::msg::AttitudeCommand::MODE_DIRECT_TORQUE;
            attitudeCommandPub_->publish(attitude);
            return;
        }

        const AttitudeSetpoint setpoint = attitudeController_->compute(command.force, yaw);
        if (!setpoint.valid) {
            return;
        }
        arcmsgs::msg::AttitudeCommand attitude;
        attitude.header = message.header;
        attitude.orientation.w = setpoint.orientation.w();
        attitude.orientation.x = setpoint.orientation.x();
        attitude.orientation.y = setpoint.orientation.y();
        attitude.orientation.z = setpoint.orientation.z();
        attitude.thrust = setpoint.thrust;
        attitude.torque.x = command.torque.x();
        attitude.torque.y = command.torque.y();
        attitude.torque.z = command.torque.z();
        for (int i = 0; i < 4; ++ i) {
            attitude.arm_joint[i] = command.joint[i];
        }
        attitude.gripper = command.gripper;
        attitude.mode = arcmsgs::msg::AttitudeCommand::MODE_NEWTON_THRUST;
        attitudeCommandPub_->publish(attitude);
    }
    void publishState_(const SkillOutput& output) {
        arcmsgs::msg::GraspState message;
        message.header.stamp = node_->now();
        message.target_id = output.targetId;
        message.state = static_cast<uint8_t>(output.state);
        message.result = static_cast<uint8_t>(output.result);
        message.detail = output.detail;
        statePub_->publish(message);
        if (wrenchEstPub_ && wrenchParams_.enabled && hasLastAppliedWrench_) {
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
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<arcmsgs::msg::TargetPose>::SharedPtr targetSub_;
    GraspState lastMissionState_{GraspState::IDLE};
    bool warmUpEnabled_{true};
    double warmUpInterval_{0.05};
    double warmUpMaxStateAge_{0.1};
    double lastWarmUpTime_{-1.0};
    rclcpp::Subscription<arcmsgs::msg::GraspCommand>::SharedPtr commandSub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estopSub_;
    rclcpp::Subscription<arcmsgs::msg::TaskStatus>::SharedPtr taskStatusSub_;
    rclcpp::Publisher<arcmsgs::msg::UamCommand>::SharedPtr uamCommandPub_;
    rclcpp::Publisher<arcmsgs::msg::AttitudeCommand>::SharedPtr attitudeCommandPub_;
    rclcpp::Publisher<arcmsgs::msg::GraspState>::SharedPtr statePub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr eePosePub_;
    rclcpp::TimerBase::SharedPtr controlTimer_;

    std::unique_ptr<GraspController> controller_;
    std::unique_ptr<GraspObstacleMap> obstacleMap_;
    std::unique_ptr<AttitudeController> attitudeController_;
    std::unique_ptr<TaskScript> taskScript_;
    std::unique_ptr<GraspVerifier> verifier_;
    std::unique_ptr<SafetyMonitor> safetyMonitor_;
    rclcpp::Subscription<arcmsgs::msg::ActuatorWrench>::SharedPtr actuatorWrenchSub_;
    rclcpp::Publisher<arcmsgs::msg::WrenchEstimate>::SharedPtr wrenchEstPub_;
    UamState state_;
    GraspTarget lastTarget_;
    GraspTarget lastTargetWorld_;
    GraspMissionConfig missionConfig_;
    std::string taskType_{"grasp"};
    bool toolMode_{false};
    double toolReachOffset_{0.25};
    double toolReachStableDuration_{0.15};
    double toolReachTimeout_{10.0};
    double toolContactDepth_{0.02};
    double toolContactDuration_{0.5};
    double toolContactStableDuration_{0.1};
    double toolContactHoldDuration_{0.4};
    double toolContactTimeout_{6.0};
    double toolContactAlongTolerance_{0.006};
    double toolContactLateralTolerance_{0.025};
    double toolContactRotationTolerance_{0.1};
    bool toolContactUseTaskSuccess_{false};
    std::string taskStatusTopic_{"sim/task_status"};
    bool taskSuccessLatched_{false};
    double toolRetreatDistance_{0.25};
    double toolRetreatDuration_{1.0};
    double toolTargetLostTimeout_{0.5};
    Vec3d pullLeverStartOffset_{0.0, 0.10, -0.09};
    Vec3d pullLeverDirection_{0.0, -1.0, -0.4};
    double pullLeverDistance_{0.30};
    double pullLeverDuration_{3.0};
    double pullLeverTimeout_{12.0};
    Vec3d pushSliderStartOffset_{0.057, 0.0, -0.01};
    Vec3d pushSliderDirection_{-1.0, 0.0, 0.0};
    double pushSliderDistance_{1.02};
    double pushSliderDuration_{7.0};
    double pushSliderTimeout_{15.0};
    std::vector<std::string> jointNames_;

    double controlRate_{100.0};
    double controlDt_{0.01};
    double maxControlStateAge_{0.05};
    double measuredDt_{0.01};
    double lastControlStamp_{-1.0};
    double targetTimeout_{0.5};
    double minTargetZ_{0.0};
    double maxTargetAge_{0.15};
    std::string baseFrame_{"base_link"};
    std::string worldFrame_{"world"};
    int frameMismatchCount_{0};
    double mass_{4.3};
    double hoverThrustScale_{1.0};
    bool doneMpcHold_{false};
    double payloadMass_{0.05};
    Vec3d payloadCom_{Vec3d::Zero()};
    bool payloadActive_{false};
    WrenchEstimator wrenchEstimator_;
    WrenchEstimatorParams wrenchParams_;
    WrenchEstimate lastAppliedWrench_;
    bool hasLastAppliedWrench_{false};
    uint8_t lastAppliedWrenchBackend_{0};
    double lastAppliedWrenchSolveMs_{0.0};
    std::string wrenchBackend_{"analytic"};
    bool actuatorWrenchEnabled_{false};
    std::string actuatorWrenchTopic_{"actuator/wrench"};
    double actuatorWrenchTimeout_{0.05};
    BufferedActuatorWrenchSource actuatorWrenchSource_;
    Vec4d jointBias_{Vec4d::Zero()};
    Vec4d armJointKp_{Vec4d::Constant(50.0)};
    Vec4d armJointKd_{Vec4d::Constant(1.0)};
    ArmDynamicsParams armDynamicsParams_;
    int lastWrenchState_{0};
#ifdef ARC_HAVE_WRENCH_MHE
    std::unique_ptr<MheWrenchEstimator> mheEstimator_;
    WrenchMheParams wrenchMheParams_;
    int lastMheState_{0};
#endif
    UamCommand lastUamCommand_;
    bool hasLastUamCommand_{false};
    bool preGrasp_{true};
    bool hasOdom_{false};
    bool hasJoint_{false};
    bool hasHoverYaw_{false};
    double hoverYaw_{0.0};
    bool targetReceived_{false};
    bool targetWasHigh_{false};
    bool emergencyStop_{false};
    double lastOdomStamp_{0.0};
    double lastJointStamp_{0.0};
    double jointStamp_{-1.0};
    double lastTargetStamp_{0.0};
    double lastTargetYaw_{0.0};
    std::string lioStatusTopic_;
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
